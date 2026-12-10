#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from pymavlink import mavutil


class MavlinkFailsafeBridge(Node):
    def __init__(self):
        super().__init__('mavlink_failsafe_bridge')

        # Parametreler
        self.declare_parameter('connection_url', 'udpin:127.0.0.1:14550')
        self.declare_parameter('heartbeat_timeout', 1.5)

        self.conn_url = self.get_parameter('connection_url').value
        self.timeout_sec = self.get_parameter('heartbeat_timeout').value

        # ROS 2 Yayıncıları (GCS ve izleme araçları için)
        self.pub_status = self.create_publisher(String, '/telemetry/link_status', 10)
        self.pub_mode = self.create_publisher(String, '/telemetry/flight_mode', 10)
        self.pub_alt = self.create_publisher(Float32, '/telemetry/altitude', 10)
        self.pub_bat = self.create_publisher(Float32, '/telemetry/battery', 10)
        self.pub_latency = self.create_publisher(Float32, '/telemetry/latency_ms', 10)
        self.pub_loss = self.create_publisher(Float32, '/telemetry/packet_loss', 10)

        # GCS'den gelen test ve komut abonelikleri
        self.sub_fault = self.create_subscription(
            Bool, '/command/simulate_link_loss', self.fault_callback, 10
        )
        self.sub_cmd = self.create_subscription(
            String, '/command/vehicle_action', self.command_callback, 10
        )

        # MAVLink bağlantısı
        self.get_logger().info(f'MAVLink baglantisi bekleniyor: {self.conn_url}')
        self.master = mavutil.mavlink_connection(self.conn_url)
        self.master.wait_heartbeat()
        self.get_logger().info(
            f'Heartbeat alindi! (System ID: {self.master.target_system})'
        )

        # Veri akış hızını (4 Hz) talep et
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            4,
            1
        )

        # Durum değişkenleri
        self.last_hb_time = time.time()
        self.last_pkt_time = time.time()
        self.simulate_loss = False
        self.failsafe_triggered = False
        self.current_mode = 'UNKNOWN'
        self.altitude = 0.0
        self.battery = 100.0
        self.latency_ms = 0.0

        # 20 Hz döngü (50 ms)
        self.timer = self.create_timer(0.05, self.loop)

    def fault_callback(self, msg: Bool):
        self.simulate_loss = msg.data
        state_text = 'AKTIF (Paketler kesiliyor)' if self.simulate_loss else 'NORMAL'
        self.get_logger().warn(f'Yapay Baglanti Kesintisi Testi: {state_text}')
        if not self.simulate_loss:
            self.last_hb_time = time.time()
            self.failsafe_triggered = False

    def command_callback(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd == 'RTL':
            self.set_flight_mode('RTL')
        elif cmd == 'GUIDED':
            self.set_flight_mode('GUIDED')
        elif cmd == 'ARM_TAKEOFF':
            self.arm_and_takeoff(10.0)

    def set_flight_mode(self, mode_name: str):
        mode_mapping = self.master.mode_mapping()
        if mode_mapping and mode_name in mode_mapping:
            mode_id = mode_mapping[mode_name]
            self.master.mav.set_mode_send(
                self.master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id
            )
            self.get_logger().info(f'Ucus modu komutu gonderildi: {mode_name}')

    def arm_and_takeoff(self, target_alt: float):
        self.set_flight_mode('GUIDED')
        time.sleep(0.3)
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0
        )
        time.sleep(0.5)
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, target_alt
        )
        self.get_logger().info(f'ARM ve {target_alt}m kalkis komutu gonderildi.')

    def loop(self):
        now = time.time()

        # Yapay bağlantı kopması aktifse gelen paketleri yok say
        if not self.simulate_loss:
            while True:
                msg = self.master.recv_match(blocking=False)
                if msg is None:
                    break
                msg_type = msg.get_type()
                dt = (now - self.last_pkt_time) * 1000.0
                self.last_pkt_time = now

                if msg_type == 'HEARTBEAT':
                    self.last_hb_time = now
                    self.latency_ms = min(dt, 999.0)
                    self.current_mode = mavutil.mode_string_v10(msg)
                elif msg_type == 'GLOBAL_POSITION_INT':
                    self.altitude = msg.relative_alt / 1000.0
                elif msg_type == 'SYS_STATUS':
                    if msg.battery_remaining >= 0:
                        self.battery = float(msg.battery_remaining)

        # Watchdog (Heartbeat zaman aşımı denetimi)
        elapsed_hb = now - self.last_hb_time
        if elapsed_hb > self.timeout_sec:
            link_state = 'LINK_LOST'
            if not self.failsafe_triggered:
                self.get_logger().error(
                    f'FAILSAFE TETIKLENDI! {elapsed_hb:.2f}s heartbeat alinamadi -> RTL gonderiliyor.'
                )
                self.set_flight_mode('RTL')
                self.failsafe_triggered = True
        else:
            link_state = 'CONNECTED'

        # Paket kaybı tahmini (%)
        loss_pct = 100.0 if link_state == 'LINK_LOST' else max(0.0, (elapsed_hb - 1.0) * 50.0)
        loss_pct = min(100.0, loss_pct)

        # ROS 2 Topic yayınları
        self.pub_status.publish(String(data=link_state))
        self.pub_mode.publish(String(data=self.current_mode))
        self.pub_alt.publish(Float32(data=float(self.altitude)))
        self.pub_bat.publish(Float32(data=float(self.battery)))
        self.pub_latency.publish(Float32(data=float(self.latency_ms)))
        self.pub_loss.publish(Float32(data=float(loss_pct)))


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkFailsafeBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
