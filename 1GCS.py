#!/usr/bin/env python3
"""
Complete Mission Planner Ground Control Station (GCS)
A comprehensive drone mission planning and control application
"""

import sys
import json
import time
import math
import threading
from datetime import datetime
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
from enum import Enum

try:
    from PyQt5.QtWidgets import *
    from PyQt5.QtCore import *
    from PyQt5.QtGui import *
    from PyQt5.QtWebEngineWidgets import QWebEngineView
except ImportError:
    print("PyQt5 not installed. Installing required packages:")
    print("pip install PyQt5 PyQtWebEngine")
    sys.exit(1)

# MAVLink imports
try:
    from dronekit import connect, VehicleMode, LocationGlobal, LocationGlobalRelative, Command
    from pymavlink import mavutil
    import dronekit_sitl
except ImportError:
    print("DroneKit not installed. Installing required packages:")
    print("pip install dronekit pymavlink")
    sys.exit(1)

class ConnectionType(Enum):
    SITL = "SITL Simulator"
    TCP = "TCP Connection" 
    SERIAL = "Serial Port"
    UDP = "UDP Connection"

class FlightMode(Enum):
    MANUAL = "Manual"
    STABILIZE = "Stabilize"
    ACRO = "Acro"
    ALT_HOLD = "Alt Hold"
    AUTO = "Auto"
    GUIDED = "Guided"
    LOITER = "Loiter"
    RTL = "Return to Launch"
    CIRCLE = "Circle"
    LAND = "Land"
    BRAKE = "Brake"

@dataclass
class WaypointData:
    seq: int
    lat: float
    lon: float
    alt: float
    command: int = 16  # MAV_CMD_NAV_WAYPOINT
    param1: float = 0
    param2: float = 0
    param3: float = 0
    param4: float = 0
    autocontinue: bool = True

class VehicleStatus:
    def __init__(self):
        self.connected = False
        self.armed = False
        self.mode = "Unknown"
        self.gps_fix = 0
        self.satellites = 0
        self.battery_voltage = 0.0
        self.battery_current = 0.0
        self.battery_remaining = 0
        self.altitude = 0.0
        self.groundspeed = 0.0
        self.airspeed = 0.0
        self.heading = 0
        self.lat = 0.0
        self.lon = 0.0
        self.home_lat = 0.0
        self.home_lon = 0.0

class ConnectionDialog(QDialog):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Vehicle Connection")
        self.setFixedSize(400, 300)
        self.connection_string = ""
        self.connection_type = ConnectionType.SITL
        self.setup_ui()
    
    def setup_ui(self):
        layout = QVBoxLayout()
        
        # Connection type selection
        type_group = QGroupBox("Connection Type")
        type_layout = QVBoxLayout()
        
        self.sitl_radio = QRadioButton("SITL Simulator (Automatic)")
        self.tcp_radio = QRadioButton("TCP Connection")
        self.serial_radio = QRadioButton("Serial Port")
        self.udp_radio = QRadioButton("UDP Connection")
        
        self.sitl_radio.setChecked(True)
        
        type_layout.addWidget(self.sitl_radio)
        type_layout.addWidget(self.tcp_radio)
        type_layout.addWidget(self.serial_radio)
        type_layout.addWidget(self.udp_radio)
        type_group.setLayout(type_layout)
        
        # Connection parameters
        params_group = QGroupBox("Connection Parameters")
        params_layout = QGridLayout()
        
        params_layout.addWidget(QLabel("Host/Port:"), 0, 0)
        self.host_edit = QLineEdit("127.0.0.1")
        self.port_edit = QLineEdit("14550")
        params_layout.addWidget(self.host_edit, 0, 1)
        params_layout.addWidget(self.port_edit, 0, 2)
        
        params_layout.addWidget(QLabel("Baud Rate:"), 1, 0)
        self.baud_combo = QComboBox()
        self.baud_combo.addItems(["9600", "57600", "115200", "230400", "460800", "921600"])
        self.baud_combo.setCurrentText("115200")
        params_layout.addWidget(self.baud_combo, 1, 1, 1, 2)
        
        params_group.setLayout(params_layout)
        
        # Buttons
        button_layout = QHBoxLayout()
        self.connect_btn = QPushButton("Connect")
        self.cancel_btn = QPushButton("Cancel")
        
        self.connect_btn.clicked.connect(self.accept)
        self.cancel_btn.clicked.connect(self.reject)
        
        button_layout.addWidget(self.connect_btn)
        button_layout.addWidget(self.cancel_btn)
        
        layout.addWidget(type_group)
        layout.addWidget(params_group)
        layout.addLayout(button_layout)
        
        self.setLayout(layout)
        
        # Connect radio button signals
        self.sitl_radio.toggled.connect(self.update_connection_type)
        self.tcp_radio.toggled.connect(self.update_connection_type)
        self.serial_radio.toggled.connect(self.update_connection_type)
        self.udp_radio.toggled.connect(self.update_connection_type)
    
    def update_connection_type(self):
        if self.sitl_radio.isChecked():
            self.connection_type = ConnectionType.SITL
            self.host_edit.setEnabled(False)
            self.port_edit.setEnabled(False)
            self.baud_combo.setEnabled(False)
        elif self.tcp_radio.isChecked():
            self.connection_type = ConnectionType.TCP
            self.host_edit.setEnabled(True)
            self.port_edit.setEnabled(True)
            self.baud_combo.setEnabled(False)
        elif self.serial_radio.isChecked():
            self.connection_type = ConnectionType.SERIAL
            self.host_edit.setEnabled(True)
            self.host_edit.setText("/dev/ttyUSB0")
            self.port_edit.setEnabled(False)
            self.baud_combo.setEnabled(True)
        elif self.udp_radio.isChecked():
            self.connection_type = ConnectionType.UDP
            self.host_edit.setEnabled(True)
            self.port_edit.setEnabled(True)
            self.baud_combo.setEnabled(False)
    
    def get_connection_string(self):
        if self.connection_type == ConnectionType.SITL:
            return "sitl"
        elif self.connection_type == ConnectionType.TCP:
            return f"tcp:{self.host_edit.text()}:{self.port_edit.text()}"
        elif self.connection_type == ConnectionType.SERIAL:
            return f"{self.host_edit.text()}:{self.baud_combo.currentText()}"
        elif self.connection_type == ConnectionType.UDP:
            return f"udp:{self.host_edit.text()}:{self.port_edit.text()}"

class StatusWidget(QWidget):
    def __init__(self):
        super().__init__()
        self.status = VehicleStatus()
        self.setup_ui()
        
    def setup_ui(self):
        layout = QGridLayout()
        
        # Connection Status
        layout.addWidget(QLabel("Connection:"), 0, 0)
        self.connection_label = QLabel("Disconnected")
        self.connection_label.setStyleSheet("color: red; font-weight: bold;")
        layout.addWidget(self.connection_label, 0, 1)
        
        # Armed Status
        layout.addWidget(QLabel("Armed:"), 0, 2)
        self.armed_label = QLabel("Disarmed")
        layout.addWidget(self.armed_label, 0, 3)
        
        # Flight Mode
        layout.addWidget(QLabel("Mode:"), 1, 0)
        self.mode_label = QLabel("Unknown")
        layout.addWidget(self.mode_label, 1, 1)
        
        # GPS Status
        layout.addWidget(QLabel("GPS:"), 1, 2)
        self.gps_label = QLabel("No Fix")
        layout.addWidget(self.gps_label, 1, 3)
        
        # Battery
        layout.addWidget(QLabel("Battery:"), 2, 0)
        self.battery_label = QLabel("Unknown")
        layout.addWidget(self.battery_label, 2, 1)
        
        # Altitude
        layout.addWidget(QLabel("Altitude:"), 2, 2)
        self.altitude_label = QLabel("0 m")
        layout.addWidget(self.altitude_label, 2, 3)
        
        # Speed
        layout.addWidget(QLabel("Speed:"), 3, 0)
        self.speed_label = QLabel("0 m/s")
        layout.addWidget(self.speed_label, 3, 1)
        
        # Heading
        layout.addWidget(QLabel("Heading:"), 3, 2)
        self.heading_label = QLabel("0°")
        layout.addWidget(self.heading_label, 3, 3)
        
        self.setLayout(layout)
    
    def update_status(self, status: VehicleStatus):
        self.status = status
        
        # Update connection
        if status.connected:
            self.connection_label.setText("Connected")
            self.connection_label.setStyleSheet("color: green; font-weight: bold;")
        else:
            self.connection_label.setText("Disconnected")
            self.connection_label.setStyleSheet("color: red; font-weight: bold;")
        
        # Update armed status
        if status.armed:
            self.armed_label.setText("Armed")
            self.armed_label.setStyleSheet("color: red; font-weight: bold;")
        else:
            self.armed_label.setText("Disarmed")
            self.armed_label.setStyleSheet("color: green;")
        
        # Update other fields
        self.mode_label.setText(status.mode)
        self.gps_label.setText(f"Fix: {status.gps_fix} Sats: {status.satellites}")
        self.battery_label.setText(f"{status.battery_voltage:.1f}V ({status.battery_remaining}%)")
        self.altitude_label.setText(f"{status.altitude:.1f} m")
        self.speed_label.setText(f"{status.groundspeed:.1f} m/s")
        self.heading_label.setText(f"{status.heading}°")

class MissionPlannerWidget(QWidget):
    def __init__(self):
        super().__init__()
        self.waypoints: List[WaypointData] = []
        self.setup_ui()
    
    def setup_ui(self):
        layout = QVBoxLayout()
        
        # Mission controls
        controls_layout = QHBoxLayout()
        
        self.load_btn = QPushButton("Load Mission")
        self.save_btn = QPushButton("Save Mission")
        self.upload_btn = QPushButton("Upload to Vehicle")
        self.download_btn = QPushButton("Download from Vehicle")
        self.clear_btn = QPushButton("Clear Mission")
        
        controls_layout.addWidget(self.load_btn)
        controls_layout.addWidget(self.save_btn)
        controls_layout.addWidget(self.upload_btn)
        controls_layout.addWidget(self.download_btn)
        controls_layout.addWidget(self.clear_btn)
        controls_layout.addStretch()
        
        # Waypoints table
        self.waypoints_table = QTableWidget()
        self.waypoints_table.setColumnCount(8)
        self.waypoints_table.setHorizontalHeaderLabels([
            "Seq", "Command", "Latitude", "Longitude", "Altitude", 
            "Param1", "Param2", "Param3"
        ])
        self.waypoints_table.horizontalHeader().setStretchLastSection(True)
        
        # Add waypoint controls
        add_layout = QHBoxLayout()
        
        self.lat_edit = QDoubleSpinBox()
        self.lat_edit.setRange(-90, 90)
        self.lat_edit.setDecimals(7)
        self.lat_edit.setValue(37.7749)  # Default to San Francisco
        
        self.lon_edit = QDoubleSpinBox()
        self.lon_edit.setRange(-180, 180)
        self.lon_edit.setDecimals(7)
        self.lon_edit.setValue(-122.4194)
        
        self.alt_edit = QDoubleSpinBox()
        self.alt_edit.setRange(0, 10000)
        self.alt_edit.setValue(50)
        
        self.add_wp_btn = QPushButton("Add Waypoint")
        self.remove_wp_btn = QPushButton("Remove Selected")
        
        add_layout.addWidget(QLabel("Lat:"))
        add_layout.addWidget(self.lat_edit)
        add_layout.addWidget(QLabel("Lon:"))
        add_layout.addWidget(self.lon_edit)
        add_layout.addWidget(QLabel("Alt:"))
        add_layout.addWidget(self.alt_edit)
        add_layout.addWidget(self.add_wp_btn)
        add_layout.addWidget(self.remove_wp_btn)
        add_layout.addStretch()
        
        layout.addLayout(controls_layout)
        layout.addWidget(self.waypoints_table)
        layout.addLayout(add_layout)
        
        self.setLayout(layout)
        
        # Connect signals
        self.add_wp_btn.clicked.connect(self.add_waypoint)
        self.remove_wp_btn.clicked.connect(self.remove_waypoint)
        self.clear_btn.clicked.connect(self.clear_mission)
        self.load_btn.clicked.connect(self.load_mission)
        self.save_btn.clicked.connect(self.save_mission)
    
    def add_waypoint(self):
        seq = len(self.waypoints)
        waypoint = WaypointData(
            seq=seq,
            lat=self.lat_edit.value(),
            lon=self.lon_edit.value(),
            alt=self.alt_edit.value()
        )
        self.waypoints.append(waypoint)
        self.update_table()
    
    def remove_waypoint(self):
        current_row = self.waypoints_table.currentRow()
        if current_row >= 0 and current_row < len(self.waypoints):
            self.waypoints.pop(current_row)
            # Update sequence numbers
            for i, wp in enumerate(self.waypoints):
                wp.seq = i
            self.update_table()
    
    def clear_mission(self):
        self.waypoints.clear()
        self.update_table()
    
    def update_table(self):
        self.waypoints_table.setRowCount(len(self.waypoints))
        for i, wp in enumerate(self.waypoints):
            self.waypoints_table.setItem(i, 0, QTableWidgetItem(str(wp.seq)))
            self.waypoints_table.setItem(i, 1, QTableWidgetItem(str(wp.command)))
            self.waypoints_table.setItem(i, 2, QTableWidgetItem(f"{wp.lat:.7f}"))
            self.waypoints_table.setItem(i, 3, QTableWidgetItem(f"{wp.lon:.7f}"))
            self.waypoints_table.setItem(i, 4, QTableWidgetItem(f"{wp.alt:.1f}"))
            self.waypoints_table.setItem(i, 5, QTableWidgetItem(f"{wp.param1:.1f}"))
            self.waypoints_table.setItem(i, 6, QTableWidgetItem(f"{wp.param2:.1f}"))
            self.waypoints_table.setItem(i, 7, QTableWidgetItem(f"{wp.param3:.1f}"))
    
    def load_mission(self):
        filename, _ = QFileDialog.getOpenFileName(
            self, "Load Mission", "", "Mission Files (*.mission);;All Files (*)"
        )
        if filename:
            try:
                with open(filename, 'r') as f:
                    data = json.load(f)
                    self.waypoints = [WaypointData(**wp) for wp in data['waypoints']]
                    self.update_table()
                    QMessageBox.information(self, "Success", "Mission loaded successfully!")
            except Exception as e:
                QMessageBox.critical(self, "Error", f"Failed to load mission: {str(e)}")
    
    def save_mission(self):
        if not self.waypoints:
            QMessageBox.warning(self, "Warning", "No waypoints to save!")
            return
            
        filename, _ = QFileDialog.getSaveFileName(
            self, "Save Mission", "", "Mission Files (*.mission);;All Files (*)"
        )
        if filename:
            try:
                data = {
                    'waypoints': [
                        {
                            'seq': wp.seq,
                            'lat': wp.lat,
                            'lon': wp.lon,
                            'alt': wp.alt,
                            'command': wp.command,
                            'param1': wp.param1,
                            'param2': wp.param2,
                            'param3': wp.param3,
                            'param4': wp.param4,
                            'autocontinue': wp.autocontinue
                        } for wp in self.waypoints
                    ]
                }
                with open(filename, 'w') as f:
                    json.dump(data, f, indent=2)
                QMessageBox.information(self, "Success", "Mission saved successfully!")
            except Exception as e:
                QMessageBox.critical(self, "Error", f"Failed to save mission: {str(e)}")

class FlightControlWidget(QWidget):
    def __init__(self):
        super().__init__()
        self.setup_ui()
    
    def setup_ui(self):
        layout = QVBoxLayout()
        
        # Mode selection
        mode_group = QGroupBox("Flight Mode")
        mode_layout = QGridLayout()
        
        self.mode_combo = QComboBox()
        for mode in FlightMode:
            self.mode_combo.addItem(mode.value)
        
        self.set_mode_btn = QPushButton("Set Mode")
        
        mode_layout.addWidget(QLabel("Mode:"), 0, 0)
        mode_layout.addWidget(self.mode_combo, 0, 1)
        mode_layout.addWidget(self.set_mode_btn, 0, 2)
        mode_group.setLayout(mode_layout)
        
        # Arm/Disarm
        arm_group = QGroupBox("Vehicle Control")
        arm_layout = QHBoxLayout()
        
        self.arm_btn = QPushButton("ARM")
        self.disarm_btn = QPushButton("DISARM")
        self.takeoff_btn = QPushButton("TAKEOFF")
        self.land_btn = QPushButton("LAND")
        self.rtl_btn = QPushButton("RETURN TO LAUNCH")
        
        self.arm_btn.setStyleSheet("background-color: #ff6b6b; color: white; font-weight: bold;")
        self.disarm_btn.setStyleSheet("background-color: #51cf66; color: white; font-weight: bold;")
        self.takeoff_btn.setStyleSheet("background-color: #339af0; color: white; font-weight: bold;")
        self.land_btn.setStyleSheet("background-color: #ff922b; color: white; font-weight: bold;")
        self.rtl_btn.setStyleSheet("background-color: #7950f2; color: white; font-weight: bold;")
        
        arm_layout.addWidget(self.arm_btn)
        arm_layout.addWidget(self.disarm_btn)
        arm_layout.addWidget(self.takeoff_btn)
        arm_layout.addWidget(self.land_btn)
        arm_layout.addWidget(self.rtl_btn)
        arm_group.setLayout(arm_layout)
        
        # Mission control
        mission_group = QGroupBox("Mission Control")
        mission_layout = QHBoxLayout()
        
        self.start_mission_btn = QPushButton("START MISSION")
        self.pause_mission_btn = QPushButton("PAUSE MISSION")
        self.resume_mission_btn = QPushButton("RESUME MISSION")
        self.stop_mission_btn = QPushButton("STOP MISSION")
        
        mission_layout.addWidget(self.start_mission_btn)
        mission_layout.addWidget(self.pause_mission_btn)
        mission_layout.addWidget(self.resume_mission_btn)
        mission_layout.addWidget(self.stop_mission_btn)
        mission_group.setLayout(mission_layout)
        
        # Manual control
        manual_group = QGroupBox("Manual Control")
        manual_layout = QGridLayout()
        
        self.altitude_spin = QDoubleSpinBox()
        self.altitude_spin.setRange(0, 1000)
        self.altitude_spin.setValue(50)
        self.altitude_spin.setSuffix(" m")
        
        manual_layout.addWidget(QLabel("Target Altitude:"), 0, 0)
        manual_layout.addWidget(self.altitude_spin, 0, 1)
        manual_group.setLayout(manual_layout)
        
        layout.addWidget(mode_group)
        layout.addWidget(arm_group)
        layout.addWidget(mission_group)
        layout.addWidget(manual_group)
        layout.addStretch()
        
        self.setLayout(layout)

class ParametersWidget(QWidget):
    def __init__(self):
        super().__init__()
        self.parameters = {}
        self.setup_ui()
    
    def setup_ui(self):
        layout = QVBoxLayout()
        
        # Controls
        controls_layout = QHBoxLayout()
        self.refresh_btn = QPushButton("Refresh Parameters")
        self.load_btn = QPushButton("Load from File")
        self.save_btn = QPushButton("Save to File")
        
        controls_layout.addWidget(self.refresh_btn)
        controls_layout.addWidget(self.load_btn)
        controls_layout.addWidget(self.save_btn)
        controls_layout.addStretch()
        
        # Search
        search_layout = QHBoxLayout()
        search_layout.addWidget(QLabel("Search:"))
        self.search_edit = QLineEdit()
        search_layout.addWidget(self.search_edit)
        
        # Parameters table
        self.params_table = QTableWidget()
        self.params_table.setColumnCount(3)
        self.params_table.setHorizontalHeaderLabels(["Parameter", "Value", "Description"])
        self.params_table.horizontalHeader().setStretchLastSection(True)
        
        layout.addLayout(controls_layout)
        layout.addLayout(search_layout)
        layout.addWidget(self.params_table)
        
        self.setLayout(layout)
        
        # Connect signals
        self.search_edit.textChanged.connect(self.filter_parameters)
    
    def filter_parameters(self, text):
        for i in range(self.params_table.rowCount()):
            item = self.params_table.item(i, 0)
            if item:
                self.params_table.setRowHidden(i, text.lower() not in item.text().lower())

class LogsWidget(QWidget):
    def __init__(self):
        super().__init__()
        self.setup_ui()
    
    def setup_ui(self):
        layout = QVBoxLayout()
        
        # Controls
        controls_layout = QHBoxLayout()
        self.clear_btn = QPushButton("Clear Logs")
        self.save_btn = QPushButton("Save Logs")
        self.auto_scroll_cb = QCheckBox("Auto Scroll")
        self.auto_scroll_cb.setChecked(True)
        
        controls_layout.addWidget(self.clear_btn)
        controls_layout.addWidget(self.save_btn)
        controls_layout.addWidget(self.auto_scroll_cb)
        controls_layout.addStretch()
        
        # Log display
        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setFont(QFont("Courier", 9))
        
        layout.addLayout(controls_layout)
        layout.addWidget(self.log_text)
        
        self.setLayout(layout)
        
        # Connect signals
        self.clear_btn.clicked.connect(self.clear_logs)
        self.save_btn.clicked.connect(self.save_logs)
    
    def add_log_message(self, message):
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        formatted_message = f"[{timestamp}] {message}"
        self.log_text.append(formatted_message)
        
        if self.auto_scroll_cb.isChecked():
            scrollbar = self.log_text.verticalScrollBar()
            scrollbar.setValue(scrollbar.maximum())
    
    def clear_logs(self):
        self.log_text.clear()
    
    def save_logs(self):
        filename, _ = QFileDialog.getSaveFileName(
            self, "Save Logs", "", "Log Files (*.log);;All Files (*)"
        )
        if filename:
            try:
                with open(filename, 'w') as f:
                    f.write(self.log_text.toPlainText())
                QMessageBox.information(self, "Success", "Logs saved successfully!")
            except Exception as e:
                QMessageBox.critical(self, "Error", f"Failed to save logs: {str(e)}")

class MissionPlannerGCS(QMainWindow):
    def __init__(self):
        super().__init__()
        self.vehicle = None
        self.sitl = None
        self.status = VehicleStatus()
        self.status_timer = QTimer()
        self.status_timer.timeout.connect(self.update_vehicle_status)
        
        self.setup_ui()
        self.setup_menu()
        self.setup_statusbar()
        
        self.setWindowTitle("Mission Planner GCS v1.0")
        self.setGeometry(100, 100, 1400, 900)
        
        # Apply modern stylesheet
        self.setStyleSheet("""
            QMainWindow {
                background-color: #f5f5f5;
            }
            QTabWidget::pane {
                border: 1px solid #c0c0c0;
                background-color: white;
            }
            QTabBar::tab {
                background-color: #e0e0e0;
                border: 1px solid #c0c0c0;
                border-bottom: none;
                padding: 8px 16px;
                margin-right: 2px;
            }
            QTabBar::tab:selected {
                background-color: white;
                border-bottom: 1px solid white;
            }
            QGroupBox {
                font-weight: bold;
                border: 2px solid #cccccc;
                border-radius: 5px;
                margin: 3px;
                padding-top: 10px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px 0 5px;
            }
            QPushButton {
                padding: 6px 12px;
                border: 1px solid #ccc;
                border-radius: 3px;
                background-color: #f8f8f8;
            }
            QPushButton:hover {
                background-color: #e8e8e8;
            }
            QPushButton:pressed {
                background-color: #d8d8d8;
            }
        """)
    
    def setup_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        
        layout = QVBoxLayout()
        
        # Status bar at top
        self.status_widget = StatusWidget()
        layout.addWidget(self.status_widget)
        
        # Main tabs
        self.tab_widget = QTabWidget()
        
        # Flight Control tab
        self.flight_control = FlightControlWidget()
        self.tab_widget.addTab(self.flight_control, "Flight Control")
        
        # Mission Planner tab
        self.mission_planner = MissionPlannerWidget()
        self.tab_widget.addTab(self.mission_planner, "Mission Planner")
        
        # Parameters tab
        self.parameters = ParametersWidget()
        self.tab_widget.addTab(self.parameters, "Parameters")
        
        # Logs tab
        self.logs = LogsWidget()
        self.tab_widget.addTab(self.logs, "Logs")
        
        layout.addWidget(self.tab_widget)
        
        central_widget.setLayout(layout)
        
        # Connect flight control signals
        self.flight_control.arm_btn.clicked.connect(self.arm_vehicle)
        self.flight_control.disarm_btn.clicked.connect(self.disarm_vehicle)
        self.flight_control.takeoff_btn.clicked.connect(self.takeoff_vehicle)
        self.flight_control.land_btn.clicked.connect(self.land_vehicle)
        self.flight_control.rtl_btn.clicked.connect(self.rtl_vehicle)
        self.flight_control.set_mode_btn.clicked.connect(self.set_flight_mode)
    
    def setup_menu(self):
        menubar = self.menuBar()
        
        # Connection menu
        connection_menu = menubar.addMenu('Connection')
        
        connect_action = QAction('Connect to Vehicle...', self)
        connect_action.setShortcut('Ctrl+C')
        connect_action.triggered.connect(self.connect_vehicle_dialog)
        connection_menu.addAction(connect_action)
        
        disconnect_action = QAction('Disconnect', self)
        disconnect_action.setShortcut('Ctrl+D')
        disconnect_action.triggered.connect(self.disconnect_vehicle)
        connection_menu.addAction(disconnect_action)
        
        connection_menu.addSeparator()
        
        exit_action = QAction('Exit', self)
        exit_action.setShortcut('Ctrl+Q')
        exit_action.triggered.connect(self.close)
        connection_menu.addAction(exit_action)
        
        # Mission menu
        mission_menu = menubar.addMenu('Mission')
        
        new_mission_action = QAction('New Mission', self)
        new_mission_action.triggered.connect(self.mission_planner.clear_mission)
        mission_menu.addAction(new_mission_action)
        
        load_mission_action = QAction('Load Mission...', self)
        load_mission_action.triggered.connect(self.mission_planner.load_mission)
        mission_menu.addAction(load_mission_action)
        
        save_mission_action = QAction('Save Mission...', self)
        save_mission_action.triggered.connect(self.mission_planner.save_mission)
        mission_menu.addAction(save_mission_action)
        
        mission_menu.addSeparator()
        
        upload_mission_action = QAction('Upload to Vehicle', self)
        upload_mission_action.triggered.connect(self.upload_mission)
        mission_menu.addAction(upload_mission_action)
        
        download_mission_action = QAction('Download from Vehicle', self)
        download_mission_action.triggered.connect(self.download_mission)
        mission_menu.addAction(download_mission_action)
        
        # Tools menu
        tools_menu = menubar.addMenu('Tools')
        
        calibrate_action = QAction('Calibrate Compass', self)
        calibrate_action.triggered.connect(self.calibrate_compass)
        tools_menu.addAction(calibrate_action)
        
        preflight_action = QAction('Preflight Check', self)
        preflight_action.triggered.connect(self.preflight_check)
        tools_menu.addAction(preflight_action)
        
        # Help menu
        help_menu = menubar.addMenu('Help')
        
        about_action = QAction('About', self)
        about_action.triggered.connect(self.show_about)
        help_menu.addAction(about_action)
    
    def setup_statusbar(self):
        self.statusBar().showMessage("Ready - Not Connected")
        
        # Add permanent widgets to status bar
        self.connection_status = QLabel("Disconnected")
        self.connection_status.setStyleSheet("color: red; font-weight: bold;")
        self.statusBar().addPermanentWidget(self.connection_status)
        
        self.message_count = QLabel("Messages: 0")
        self.statusBar().addPermanentWidget(self.message_count)
        
        self.msg_counter = 0
    
    def connect_vehicle_dialog(self):
        dialog = ConnectionDialog(self)
        if dialog.exec_() == QDialog.Accepted:
            self.connect_vehicle(dialog.get_connection_string(), dialog.connection_type)
    
    def connect_vehicle(self, connection_string, connection_type):
        self.logs.add_log_message(f"Attempting to connect via {connection_type.value}...")
        
        try:
            if connection_type == ConnectionType.SITL:
                self.logs.add_log_message("Starting SITL simulator...")
                self.sitl = dronekit_sitl.start_default()
                connection_string = self.sitl.connection_string()
                self.logs.add_log_message(f"SITL started on {connection_string}")
            
            self.logs.add_log_message(f"Connecting to vehicle on {connection_string}...")
            self.vehicle = connect(connection_string, wait_ready=True, timeout=30)
            
            if self.vehicle:
                self.status.connected = True
                self.connection_status.setText("Connected")
                self.connection_status.setStyleSheet("color: green; font-weight: bold;")
                self.statusBar().showMessage(f"Connected to vehicle via {connection_type.value}")
                
                self.logs.add_log_message("Successfully connected to vehicle!")
                self.logs.add_log_message(f"Vehicle type: {self.vehicle._vehicle_type}")
                self.logs.add_log_message(f"Firmware version: {self.vehicle.version}")
                
                # Start status updates
                self.status_timer.start(500)  # Update every 500ms
                
                # Set up message listeners
                self.setup_vehicle_listeners()
            
        except Exception as e:
            error_msg = f"Failed to connect: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "Connection Error", error_msg)
    
    def disconnect_vehicle(self):
        if self.vehicle:
            self.logs.add_log_message("Disconnecting from vehicle...")
            self.status_timer.stop()
            self.vehicle.close()
            self.vehicle = None
            
            if self.sitl:
                self.logs.add_log_message("Stopping SITL...")
                self.sitl.stop()
                self.sitl = None
            
            self.status.connected = False
            self.status.armed = False
            self.connection_status.setText("Disconnected")
            self.connection_status.setStyleSheet("color: red; font-weight: bold;")
            self.statusBar().showMessage("Disconnected")
            
            # Update status display
            self.status_widget.update_status(self.status)
            
            self.logs.add_log_message("Disconnected successfully")
    
    def setup_vehicle_listeners(self):
        """Set up MAVLink message listeners"""
        if not self.vehicle:
            return
        
        @self.vehicle.on_message('HEARTBEAT')
        def heartbeat_listener(vehicle, name, message):
            self.msg_counter += 1
            self.message_count.setText(f"Messages: {self.msg_counter}")
        
        @self.vehicle.on_message('GPS_RAW_INT')
        def gps_listener(vehicle, name, message):
            self.status.gps_fix = message.fix_type
            self.status.satellites = message.satellites_visible
        
        @self.vehicle.on_message('SYS_STATUS')
        def sys_status_listener(vehicle, name, message):
            self.status.battery_voltage = message.voltage_battery / 1000.0
            self.status.battery_current = message.current_battery / 100.0 if message.current_battery != -1 else 0
            self.status.battery_remaining = message.battery_remaining
        
        @self.vehicle.on_message('STATUSTEXT')
        def statustext_listener(vehicle, name, message):
            severity_map = {
                0: "EMERGENCY",
                1: "ALERT", 
                2: "CRITICAL",
                3: "ERROR",
                4: "WARNING",
                5: "NOTICE",
                6: "INFO",
                7: "DEBUG"
            }
            severity = severity_map.get(message.severity, "UNKNOWN")
            self.logs.add_log_message(f"[{severity}] {message.text.decode('utf-8', errors='ignore')}")
    
    def update_vehicle_status(self):
        """Update vehicle status from vehicle object"""
        if not self.vehicle:
            return
        
        try:
            self.status.connected = True
            self.status.armed = self.vehicle.armed
            self.status.mode = str(self.vehicle.mode.name)
            
            if self.vehicle.location.global_frame:
                self.status.lat = self.vehicle.location.global_frame.lat
                self.status.lon = self.vehicle.location.global_frame.lon
                self.status.altitude = self.vehicle.location.global_relative_frame.alt or 0
            
            if self.vehicle.home_location:
                self.status.home_lat = self.vehicle.home_location.lat
                self.status.home_lon = self.vehicle.home_location.lon
            
            self.status.groundspeed = self.vehicle.groundspeed or 0
            self.status.airspeed = self.vehicle.airspeed or 0
            self.status.heading = self.vehicle.heading or 0
            
            # Update status widget
            self.status_widget.update_status(self.status)
            
        except Exception as e:
            self.logs.add_log_message(f"Error updating status: {str(e)}")
    
    def arm_vehicle(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        try:
            self.logs.add_log_message("Arming vehicle...")
            self.vehicle.armed = True
            
            # Wait for arming to complete
            timeout = 10
            start_time = time.time()
            while not self.vehicle.armed and (time.time() - start_time) < timeout:
                time.sleep(0.1)
            
            if self.vehicle.armed:
                self.logs.add_log_message("Vehicle armed successfully")
            else:
                self.logs.add_log_message("Failed to arm vehicle - check prearm conditions")
                
        except Exception as e:
            error_msg = f"Error arming vehicle: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "Arm Error", error_msg)
    
    def disarm_vehicle(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        try:
            self.logs.add_log_message("Disarming vehicle...")
            self.vehicle.armed = False
            self.logs.add_log_message("Vehicle disarmed")
        except Exception as e:
            error_msg = f"Error disarming vehicle: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "Disarm Error", error_msg)
    
    def takeoff_vehicle(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        if not self.vehicle.armed:
            QMessageBox.warning(self, "Warning", "Vehicle must be armed first!")
            return
        
        altitude = self.flight_control.altitude_spin.value()
        
        try:
            self.logs.add_log_message(f"Taking off to {altitude}m...")
            self.vehicle.simple_takeoff(altitude)
            
            # Monitor takeoff progress
            def monitor_takeoff():
                while True:
                    current_alt = self.vehicle.location.global_relative_frame.alt or 0
                    if current_alt >= altitude * 0.95:
                        self.logs.add_log_message(f"Takeoff complete - altitude: {current_alt:.1f}m")
                        break
                    time.sleep(1)
            
            threading.Thread(target=monitor_takeoff, daemon=True).start()
            
        except Exception as e:
            error_msg = f"Error during takeoff: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "Takeoff Error", error_msg)
    
    def land_vehicle(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        try:
            self.logs.add_log_message("Landing vehicle...")
            self.vehicle.mode = VehicleMode("LAND")
            self.logs.add_log_message("Vehicle set to LAND mode")
        except Exception as e:
            error_msg = f"Error landing vehicle: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "Land Error", error_msg)
    
    def rtl_vehicle(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        try:
            self.logs.add_log_message("Returning to launch...")
            self.vehicle.mode = VehicleMode("RTL")
            self.logs.add_log_message("Vehicle set to RTL mode")
        except Exception as e:
            error_msg = f"Error setting RTL: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "RTL Error", error_msg)
    
    def set_flight_mode(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        mode = self.flight_control.mode_combo.currentText()
        
        try:
            self.logs.add_log_message(f"Setting flight mode to {mode}...")
            
            # Map display names to DroneKit mode names
            mode_map = {
                "Manual": "MANUAL",
                "Stabilize": "STABILIZE", 
                "Acro": "ACRO",
                "Alt Hold": "ALT_HOLD",
                "Auto": "AUTO",
                "Guided": "GUIDED",
                "Loiter": "LOITER",
                "Return to Launch": "RTL",
                "Circle": "CIRCLE",
                "Land": "LAND",
                "Brake": "BRAKE"
            }
            
            dronekit_mode = mode_map.get(mode, mode.upper())
            self.vehicle.mode = VehicleMode(dronekit_mode)
            
            # Wait for mode change
            timeout = 5
            start_time = time.time()
            while str(self.vehicle.mode.name) != dronekit_mode and (time.time() - start_time) < timeout:
                time.sleep(0.1)
            
            if str(self.vehicle.mode.name) == dronekit_mode:
                self.logs.add_log_message(f"Flight mode set to {mode}")
            else:
                self.logs.add_log_message(f"Failed to set flight mode to {mode}")
                
        except Exception as e:
            error_msg = f"Error setting flight mode: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "Mode Error", error_msg)
    
    def upload_mission(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        if not self.mission_planner.waypoints:
            QMessageBox.warning(self, "Warning", "No waypoints to upload!")
            return
        
        try:
            self.logs.add_log_message("Uploading mission to vehicle...")
            
            # Clear existing mission
            cmds = self.vehicle.commands
            cmds.clear()
            
            # Add waypoints
            for wp in self.mission_planner.waypoints:
                cmd = Command(0, 0, 0, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                             wp.command, 0, wp.autocontinue,
                             wp.param1, wp.param2, wp.param3, wp.param4,
                             wp.lat, wp.lon, wp.alt)
                cmds.add(cmd)
            
            # Upload mission
            cmds.upload()
            self.logs.add_log_message(f"Mission uploaded successfully - {len(self.mission_planner.waypoints)} waypoints")
            
        except Exception as e:
            error_msg = f"Error uploading mission: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "Upload Error", error_msg)
    
    def download_mission(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        try:
            self.logs.add_log_message("Downloading mission from vehicle...")
            
            # Download mission
            cmds = self.vehicle.commands
            cmds.download()
            cmds.wait_ready()
            
            # Convert to waypoints
            self.mission_planner.waypoints.clear()
            for i, cmd in enumerate(cmds):
                wp = WaypointData(
                    seq=i,
                    lat=cmd.x,
                    lon=cmd.y,
                    alt=cmd.z,
                    command=cmd.command,
                    param1=cmd.param1,
                    param2=cmd.param2,
                    param3=cmd.param3,
                    param4=cmd.param4,
                    autocontinue=bool(cmd.autocontinue)
                )
                self.mission_planner.waypoints.append(wp)
            
            self.mission_planner.update_table()
            self.logs.add_log_message(f"Mission downloaded successfully - {len(self.mission_planner.waypoints)} waypoints")
            
        except Exception as e:
            error_msg = f"Error downloading mission: {str(e)}"
            self.logs.add_log_message(f"ERROR: {error_msg}")
            QMessageBox.critical(self, "Download Error", error_msg)
    
    def calibrate_compass(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        reply = QMessageBox.question(self, "Compass Calibration", 
                                   "This will start compass calibration. Make sure you can rotate the vehicle in all directions.\n\nContinue?",
                                   QMessageBox.Yes | QMessageBox.No)
        
        if reply == QMessageBox.Yes:
            try:
                self.logs.add_log_message("Starting compass calibration...")
                self.vehicle.mav.command_long_send(
                    self.vehicle.target_system,
                    self.vehicle.target_component,
                    mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
                    0,
                    0, 0, 0, 0, 1, 0, 0  # Compass calibration
                )
                self.logs.add_log_message("Compass calibration started - rotate vehicle in all directions")
            except Exception as e:
                error_msg = f"Error starting compass calibration: {str(e)}"
                self.logs.add_log_message(f"ERROR: {error_msg}")
                QMessageBox.critical(self, "Calibration Error", error_msg)
    
    def preflight_check(self):
        if not self.vehicle:
            QMessageBox.warning(self, "Warning", "No vehicle connected!")
            return
        
        self.logs.add_log_message("Performing preflight check...")
        
        checks = []
        
        # Check GPS
        if self.status.gps_fix >= 3:
            checks.append("✓ GPS Fix OK")
        else:
            checks.append("✗ GPS Fix Poor")
        
        # Check battery
        if self.status.battery_voltage > 11.0:
            checks.append("✓ Battery OK")
        else:
            checks.append("✗ Battery Low")
        
        # Check arming
        if self.vehicle.is_armable:
            checks.append("✓ Vehicle Ready to Arm")
        else:
            checks.append("✗ Vehicle Not Ready to Arm")
        
        # Check mode
        if str(self.vehicle.mode.name) in ["GUIDED", "AUTO", "LOITER"]:
            checks.append("✓ Flight Mode OK")
        else:
            checks.append("⚠ Check Flight Mode")
        
        check_result = "\n".join(checks)
        self.logs.add_log_message(f"Preflight check results:\n{check_result}")
        
        QMessageBox.information(self, "Preflight Check", check_result)
    
    def show_about(self):
        about_text = """
        Mission Planner GCS v1.0
        
        A comprehensive Ground Control Station for drone/UAV operations.
        
        Features:
        • Vehicle connection and control
        • Mission planning and waypoint management
        • Real-time status monitoring
        • Parameter configuration
        • Flight logs and diagnostics
        
        Built with Python, PyQt5, and DroneKit.
        """
        
        QMessageBox.about(self, "About Mission Planner GCS", about_text)
    
    def closeEvent(self, event):
        if self.vehicle:
            reply = QMessageBox.question(self, "Confirm Exit",
                                       "Vehicle is still connected. Disconnect before exiting?",
                                       QMessageBox.Yes | QMessageBox.No | QMessageBox.Cancel)
            
            if reply == QMessageBox.Yes:
                self.disconnect_vehicle()
                event.accept()
            elif reply == QMessageBox.No:
                event.accept()
            else:
                event.ignore()
        else:
            event.accept()

def main():
    app = QApplication(sys.argv)
    
    # Set application properties
    app.setApplicationName("Mission Planner GCS")
    app.setApplicationVersion("1.0")
    app.setOrganizationName("Drone Systems")
    
    # Create and show main window
    window = MissionPlannerGCS()
    window.show()
    
    # Start the application
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()