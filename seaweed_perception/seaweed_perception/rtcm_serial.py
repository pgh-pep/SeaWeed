#!/usr/bin/env python3

import math
import threading

import rclpy
import serial
from geometry_msgs.msg import TwistWithCovarianceStamped
from pyubx2 import ERR_LOG, SET_LAYER_RAM, UBX_PROTOCOL, UBXMessage, UBXReader
from rclpy.node import Node
from rtcm_msgs.msg import Message as RtcmMessage
from sensor_msgs.msg import NavSatFix, NavSatStatus
from std_msgs.msg import String

FIX_TYPES = {0: "NO_FIX", 1: "DEAD_RECKONING", 2: "2D", 3: "3D", 4: "GNSS+DR", 5: "TIME_ONLY"}

class F9pRtkNode(Node):
    def __init__(self):
        super().__init__("f9p_rtk")

        self.port = self.declare_parameter("port", "/dev/ttyACM0").value
        self.baud = self.declare_parameter("baud", 38400).value  # ignored on USB
        self.frame_id = self.declare_parameter("frame_id", "gps").value
        self.rtcm_topic = self.declare_parameter("rtcm_topic", "/rtcm").value
        self.rate_hz = self.declare_parameter("rate_hz", 5.0).value
        self.configure = self.declare_parameter("configure", True).value
        self.disable_nmea = self.declare_parameter("disable_nmea", True).value

        self.ser = serial.Serial(self.port, self.baud, timeout=1)
        self.write_lock = threading.Lock()

        self.fix_pub = self.create_publisher(NavSatFix, "fix", 10)
        self.vel_pub = self.create_publisher(TwistWithCovarianceStamped, "fix_velocity", 10)
        self.status_pub = self.create_publisher(String, "rtk_status", 10)
        self.create_subscription(RtcmMessage, self.rtcm_topic, self.rtcm_cb, 10)

        self.rtcm_bytes = 0
        self.last_status = None
        self.create_timer(10.0, self.report)

        if self.configure:
            self.configure_receiver()

        self.running = True
        self.reader_thread = threading.Thread(target=self.read_loop, daemon=True)
        self.reader_thread.start()
        self.get_logger().info(
            f"Opened {self.port}; publishing fix, forwarding {self.rtcm_topic} -> receiver"
        )

    def configure_receiver(self):
        cfg = [
            ("CFG_RATE_MEAS", int(1000 / self.rate_hz)),
            ("CFG_MSGOUT_UBX_NAV_PVT_USB", 1),
            ("CFG_MSGOUT_UBX_NAV_PVT_UART1", 1),
            ("CFG_USBINPROT_RTCM3X", 1),
            ("CFG_UART1INPROT_RTCM3X", 1),
            ("CFG_USBOUTPROT_UBX", 1),
            ("CFG_UART1OUTPROT_UBX", 1),
        ]
        if self.disable_nmea:
            cfg += [("CFG_USBOUTPROT_NMEA", 0), ("CFG_UART1OUTPROT_NMEA", 0)]
        msg = UBXMessage.config_set(SET_LAYER_RAM, 0, cfg)
        self.write(msg.serialize())
        self.get_logger().info(f"Sent receiver config ({len(cfg)} keys, RAM layer)")

    def write(self, data: bytes):
        with self.write_lock:
            self.ser.write(data)

    def rtcm_cb(self, msg: RtcmMessage):
        data = bytes(msg.message)
        self.write(data)
        self.rtcm_bytes += len(data)

    def read_loop(self):
        reader = UBXReader(self.ser, protfilter=UBX_PROTOCOL, quitonerror=ERR_LOG)
        while self.running and rclpy.ok():
            try:
                _, parsed = reader.read()
            except Exception as e:  # noqa: BLE001 - keep the loop alive on bad bytes
                self.get_logger().warn(f"Parse error: {e}", throttle_duration_sec=5.0)
                continue
            if parsed is not None and parsed.identity == "NAV-PVT":
                self.handle_pvt(parsed)

    def handle_pvt(self, p):
        stamp = self.get_clock().now().to_msg()

        fix = NavSatFix()
        fix.header.stamp = stamp
        fix.header.frame_id = self.frame_id
        fix.latitude = float(p.lat)
        fix.longitude = float(p.lon)
        fix.altitude = p.height / 1000.0  # ellipsoid height, as NavSatFix specifies

        fix.status.service = (
            NavSatStatus.SERVICE_GPS
            | NavSatStatus.SERVICE_GLONASS
            | NavSatStatus.SERVICE_GALILEO
            | NavSatStatus.SERVICE_COMPASS
        )
        if not p.gnssFixOk or p.fixType not in (2, 3, 4):
            fix.status.status = NavSatStatus.STATUS_NO_FIX
        elif p.carrSoln > 0 or p.diffSoln:
            fix.status.status = NavSatStatus.STATUS_GBAS_FIX
        else:
            fix.status.status = NavSatStatus.STATUS_FIX

        h_var = (p.hAcc / 1000.0) ** 2
        v_var = (p.vAcc / 1000.0) ** 2
        fix.position_covariance = [h_var, 0.0, 0.0, 0.0, h_var, 0.0, 0.0, 0.0, v_var]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix_pub.publish(fix)

        vel = TwistWithCovarianceStamped()
        vel.header = fix.header
        vel.twist.twist.linear.x = p.velE / 1000.0  # ENU
        vel.twist.twist.linear.y = p.velN / 1000.0
        vel.twist.twist.linear.z = -p.velD / 1000.0
        s_var = (p.sAcc / 1000.0) ** 2
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[14] = s_var
        cov[21] = cov[28] = cov[35] = -1.0  # angular unknown
        vel.twist.covariance = cov
        self.vel_pub.publish(vel)

        status = self.rtk_label(p)
        self.status_pub.publish(String(data=status))
        if status != self.last_status:
            self.get_logger().info(
                f"Fix: {status}  sats={p.numSV}  hAcc={p.hAcc / 1000.0:.3f} m"
            )
            self.last_status = status

    @staticmethod
    def rtk_label(p) -> str:
        if not p.gnssFixOk:
            return "NO_FIX"
        if p.carrSoln == 2:
            return "RTK_FIXED"
        if p.carrSoln == 1:
            return "RTK_FLOAT"
        base = FIX_TYPES.get(p.fixType, "UNKNOWN")
        return f"{base}+DGNSS" if p.diffSoln else base

    def report(self):
        if self.rtcm_bytes == 0:
            self.get_logger().warn(f"No RTCM received on {self.rtcm_topic} in last 10 s")
        else:
            self.get_logger().info(f"Forwarded {self.rtcm_bytes} RTCM bytes in last 10 s")
        self.rtcm_bytes = 0

    def destroy_node(self):
        self.running = False
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = F9pRtkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()