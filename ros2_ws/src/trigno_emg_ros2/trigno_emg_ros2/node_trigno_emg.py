import argparse
import time
from typing import Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Header
from trigno_emg_msgs.msg import EmgPacket


def parse_channel_range(s: str) -> Tuple[int, int]:
    parts = s.split(",")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("channels must be like '0,5'")
    a, b = int(parts[0]), int(parts[1])
    if a < 0 or b < a:
        raise argparse.ArgumentTypeError("invalid channel range; need 0 <= low <= high")
    return (a, b)


class TrignoEmgNode(Node):
    def __init__(
        self,
        host: str,
        cmd_port: int,
        data_port: int,
        timeout: float,
        channels: Tuple[int, int],
        samples_per_read: int,
        fs: float,
        units: str,
        warmup_sec: float,
        topic: str = "/trigno/emg",
    ):
        super().__init__("trigno_emg_node")

        # Import local pytrigno.py (shipped inside this package)
        from .pytrigno import TrignoEMG  # type: ignore

        ch0, ch1 = channels
        self.ch0 = ch0
        self.ch1 = ch1
        self.C = ch1 - ch0 + 1
        self.N = int(samples_per_read)
        self.fs = float(fs)

        if self.N <= 0:
            raise ValueError("samples_per_read must be > 0")
        if self.fs <= 0:
            raise ValueError("fs must be > 0")

        self.publisher_ = self.create_publisher(EmgPacket, topic, qos_profile_sensor_data)

        self.dev = TrignoEMG(
            channel_range=(self.ch0, self.ch1),
            samples_per_read=self.N,
            units=units,
            host=host,
            cmd_port=cmd_port,
            data_port=data_port,
            timeout=timeout,
        )

        self.get_logger().info(
            f"Connecting to TCU host={host} cmd_port={cmd_port} data_port={data_port} "
            f"channels=({self.ch0},{self.ch1}) N={self.N} fs={self.fs} units={units} topic={topic}"
        )

        self.dev.start()
        time.sleep(float(warmup_sec))
        self.get_logger().info("Streaming started.")

        self.reads = 0
        self.total_samples = 0

    def spin_read_publish_forever(self):
        """
        Blocking loop: dev.read() blocks until N samples are available.
        Each loop publishes exactly one EmgPacket message with a ROS timestamp.
        """
        try:
            while rclpy.ok():
                data = self.dev.read()  # expected (C, N)

                if data.shape != (self.C, self.N):
                    raise RuntimeError(
                        f"Unexpected data.shape={data.shape}, expected {(self.C, self.N)}. "
                        "Check channel_range and samples_per_read."
                    )

                # ROS timestamp: receive/publish time for this packet
                stamp = self.get_clock().now().to_msg()

                msg = EmgPacket()
                msg.header = Header()
                msg.header.stamp = stamp
                msg.header.frame_id = "trigno"

                msg.channel_start = int(self.ch0)
                msg.channel_count = int(self.C)
                msg.samples_per_read = int(self.N)
                msg.fs = float(self.fs)

                # Flatten sample-major: (N,C) -> (N*C,)
                data_T = data.T.astype(np.float32, copy=False)
                msg.data = data_T.reshape(-1).tolist()

                self.publisher_.publish(msg)

                self.reads += 1
                self.total_samples += self.N

                # Let ROS process signals/callbacks
                rclpy.spin_once(self, timeout_sec=0.0)

        except KeyboardInterrupt:
            self.get_logger().info("Interrupted by user (Ctrl+C). Stopping...")
        finally:
            try:
                self.dev.stop()
            except Exception as e:
                self.get_logger().warn(f"dev.stop() failed: {e}")

            self.get_logger().info(
                f"Done. reads={self.reads}, total_samples={self.total_samples}, "
                f"channels={self.C}, samples_per_read={self.N}, fs={self.fs}"
            )


def main():
    parser = argparse.ArgumentParser(description="ROS2 publisher for Delsys Trigno EMG via TCU.")
    parser.add_argument("--host", required=True, help="Windows IP running Trigno Control Utility (TCU)")
    parser.add_argument("--cmd-port", type=int, default=50040)
    parser.add_argument("--data-port", type=int, default=50041)
    parser.add_argument("--timeout", type=float, default=10.0)

    parser.add_argument("--channels", type=parse_channel_range, default=(0, 5))
    parser.add_argument("--samples", type=int, default=20)
    parser.add_argument("--units", choices=["V", "mV", "normalized"], default="V")
    parser.add_argument("--fs", type=float, default=2000.0)
    parser.add_argument("--warmup", type=float, default=2.0)
    parser.add_argument("--topic", default="/trigno/emg")

    args = parser.parse_args()

    rclpy.init()
    node = TrignoEmgNode(
        host=args.host,
        cmd_port=args.cmd_port,
        data_port=args.data_port,
        timeout=args.timeout,
        channels=args.channels,
        samples_per_read=args.samples,
        fs=args.fs,
        units=args.units,
        warmup_sec=args.warmup,
        topic=args.topic,
    )

    node.spin_read_publish_forever()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()