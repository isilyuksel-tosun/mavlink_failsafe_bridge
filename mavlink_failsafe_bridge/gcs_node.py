#!/usr/bin/env python3
import sys
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool

from PyQt5.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QPushButton, QFrame
)
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont


class GcsRosNode(Node):
    def __init__(self):
        super().__init__('mavlink_gcs_ui')

        self.link_status = 'BEKLENIYOR'
        self.flight_mode = '-'
        self.altitude = 0.0
        self.battery = 100.0
        self.latency_ms = 0.0
        self.packet_loss = 0.0

        self.create_subscription(String, '/telemetry/link_status', self.cb_status, 10)
        self.create_subscription(String, '/telemetry/flight_mode', self.cb_mode, 10)
        self.create_subscription(Float32, '/telemetry/altitude', self.cb_alt, 10)
        self.create_subscription(Float32, '/telemetry/battery', self.cb_bat, 10)
        self.create_subscription(Float32, '/telemetry/latency_ms', self.cb_lat, 10)
        self.create_subscription(Float32, '/telemetry/packet_loss', self.cb_loss, 10)

        self.pub_fault = self.create_publisher(Bool, '/command/simulate_link_loss', 10)
        self.pub_cmd = self.create_publisher(String, '/command/vehicle_action', 10)

    def cb_status(self, msg):
        self.link_status = msg.data

    def cb_mode(self, msg):
        self.flight_mode = msg.data

    def cb_alt(self, msg):
        self.altitude = msg.data

    def cb_bat(self, msg):
        self.battery = msg.data

    def cb_lat(self, msg):
        self.latency_ms = msg.data

    def cb_loss(self, msg):
        self.packet_loss = msg.data

    def send_fault(self, active: bool):
        self.pub_fault.publish(Bool(data=active))

    def send_action(self, action: str):
        self.pub_cmd.publish(String(data=action))


class GroundControlWindow(QWidget):
    def __init__(self, ros_node: GcsRosNode):
        super().__init__()
        self.ros_node = ros_node
        self.fault_active = False
        self.init_ui()

        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self.refresh_telemetry)
        self.ui_timer.start(100)

    def init_ui(self):
        self.setWindowTitle('MAVLink - ROS 2 Telemetri ve Failsafe Yer Kontrol İstasyonu')
        self.resize(740, 440)
        self.setStyleSheet("""
            QWidget {
                background-color: #FFFFFF;
                color: #0F172A;
                font-family: 'Segoe UI', 'Ubuntu', sans-serif;
            }
            QFrame#Card {
                background-color: #F8FAFC;
                border: 1.5px solid #87CEEB;
                border-radius: 10px;
                padding: 12px;
            }
            QLabel#CardTitle {
                color: #475569;
                font-size: 12px;
                font-weight: bold;
            }
            QLabel#CardValue {
                color: #0F172A;
                font-size: 22px;
                font-weight: bold;
            }
            QPushButton {
                background-color: #00D2FF;
                color: #0F172A;
                border: none;
                border-radius: 8px;
                padding: 12px 16px;
                font-size: 13px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #87CEEB;
            }
            QPushButton#DangerBtn {
                background-color: #FEE2E2;
                color: #991B1B;
                border: 1.5px solid #EF4444;
            }
            QPushButton#DangerBtn:hover {
                background-color: #FECACA;
            }
        """)

        main_layout = QVBoxLayout()
        main_layout.setSpacing(16)
        main_layout.setContentsMargins(20, 20, 20, 20)

        # Üst Başlık ve Bağlantı Rozeti
        header_layout = QHBoxLayout()
        title = QLabel('İHA Telemetri & Failsafe Kontrol Paneli')
        title.setFont(QFont('Ubuntu', 16, QFont.Bold))

        self.badge_link = QLabel('BAĞLANTI BEKLENİYOR')
        self.badge_link.setAlignment(Qt.AlignCenter)
        self.badge_link.setStyleSheet(
            'background-color: #E0F2FE; color: #0369A1; border-radius: 6px; padding: 6px 14px; font-weight: bold;'
        )

        header_layout.addWidget(title)
        header_layout.addStretch()
        header_layout.addWidget(self.badge_link)
        main_layout.addLayout(header_layout)

        # Telemetri Kartları (2x3 Izgara)
        grid = QGridLayout()
        grid.setSpacing(12)

        self.val_mode = self.create_card(grid, 0, 0, 'UÇUŞ MODU', '-')
        self.val_alt = self.create_card(grid, 0, 1, 'BAĞIL İRTİFA', '0.0 m')
        self.val_bat = self.create_card(grid, 0, 2, 'BATARYA DURUMU', '%100')
        self.val_lat = self.create_card(grid, 1, 0, 'PAKET GECİKMESİ', '0.0 ms')
        self.val_loss = self.create_card(grid, 1, 1, 'PAKET KAYBI ORANI', '%0.0')
        self.val_fs = self.create_card(grid, 1, 2, 'FAILSAFE DURUMU', 'HAZIR (NORMAL)')

        main_layout.addLayout(grid)

        # Komuta ve Hata Enjeksiyonu Butonları
        btn_layout = QHBoxLayout()
        btn_layout.setSpacing(12)

        self.btn_takeoff = QPushButton('ARM & Kalkış (10m)')
        self.btn_takeoff.clicked.connect(lambda: self.ros_node.send_action('ARM_TAKEOFF'))

        self.btn_rtl = QPushButton('Manuel RTL (Eve Dön)')
        self.btn_rtl.clicked.connect(lambda: self.ros_node.send_action('RTL'))

        self.btn_fault = QPushButton('Bağlantı Kopmasını Simüle Et')
        self.btn_fault.setObjectName('DangerBtn')
        self.btn_fault.clicked.connect(self.toggle_fault)

        btn_layout.addWidget(self.btn_takeoff)
        btn_layout.addWidget(self.btn_rtl)
        btn_layout.addWidget(self.btn_fault)
        main_layout.addLayout(btn_layout)

        self.setLayout(main_layout)

    def create_card(self, grid, row, col, title_text, default_val):
        card = QFrame()
        card.setObjectName('Card')
        vbox = QVBoxLayout()
        lbl_title = QLabel(title_text)
        lbl_title.setObjectName('CardTitle')
        lbl_val = QLabel(default_val)
        lbl_val.setObjectName('CardValue')
        vbox.addWidget(lbl_title)
        vbox.addWidget(lbl_val)
        card.setLayout(vbox)
        grid.addWidget(card, row, col)
        return lbl_val

    def toggle_fault(self):
        self.fault_active = not self.fault_active
        self.ros_node.send_fault(self.fault_active)
        if self.fault_active:
            self.btn_fault.setText('Bağlantıyı Yeniden Kur (Normal)')
        else:
            self.btn_fault.setText('Bağlantı Kopmasını Simüle Et')

    def refresh_telemetry(self):
        status = self.ros_node.link_status
        self.val_mode.setText(self.ros_node.flight_mode)
        self.val_alt.setText(f'{self.ros_node.altitude:.1f} m')
        self.val_bat.setText(f'%{self.ros_node.battery:.0f}')
        self.val_lat.setText(f'{self.ros_node.latency_ms:.1f} ms')
        self.val_loss.setText(f'%{self.ros_node.packet_loss:.1f}')

        if status == 'LINK_LOST':
            self.badge_link.setText('BAĞLANTI KOPTU (LINK_LOST)')
            self.badge_link.setStyleSheet(
                'background-color: #FEE2E2; color: #991B1B; border-radius: 6px; padding: 6px 14px; font-weight: bold;'
            )
            self.val_fs.setText('AKTİF -> RTL')
            self.val_fs.setStyleSheet('color: #DC2626; font-size: 20px; font-weight: bold;')
        elif status == 'CONNECTED':
            self.badge_link.setText('BAĞLI (CONNECTED)')
            self.badge_link.setStyleSheet(
                'background-color: #DCFCE7; color: #166534; border-radius: 6px; padding: 6px 14px; font-weight: bold;'
            )
            self.val_fs.setText('HAZIR (NORMAL)')
            self.val_fs.setStyleSheet('color: #0F172A; font-size: 20px; font-weight: bold;')


def main(args=None):
    rclpy.init(args=args)
    ros_node = GcsRosNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(ros_node,), daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    window = GroundControlWindow(ros_node)
    window.show()
    exit_code = app.exec_()

    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
