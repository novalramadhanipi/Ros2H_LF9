#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

N = 7            # jumlah sensor (harus sama dengan tambah_ir.py)
JARAK = 0.0233   # jarak antar sensor (m)
DT = 0.02        # periode kontrol (s) -> 50 Hz


class IRFollower(Node):
    def __init__(self):
        super().__init__('ir_follower')

        self.declare_parameter('kp', 3.0)             # proportional gain
        self.declare_parameter('kd', 0.1)             # derivative gain (kecil!)
        self.declare_parameter('speed', 0.4)          # kecepatan maju maksimal (m/s)
        self.declare_parameter('threshold', 55.0)     # intensitas di bawah ini = garis
        self.declare_parameter('max_turn', 2.0)       # putaran maksimum (rad/s)
        self.declare_parameter('slow_gain', 0.3)      # 0 = tidak melambat di belokan
        self.declare_parameter('search_turn', 3.0)    # putaran saat mencari garis (rad/s)
        self.declare_parameter('search_speed', 0.02)  # kecepatan maju saat mencari garis
        self.declare_parameter('alpha', 0.35)         # tapis low-pass untuk error
        self.declare_parameter('lost_grace', 0.25)    # coast sebelum mulai mencari (s)
        self.declare_parameter('reacquire_speed', 0.04)
        self.declare_parameter('reacquire_time', 0.25)
        self.declare_parameter('finish_stop', True)
        self.declare_parameter('finish_x', 2.78)
        self.declare_parameter('finish_y', -0.92)
        self.declare_parameter('finish_half_x', 0.13)
        self.declare_parameter('finish_half_y', 0.15)


        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.intensity = [100.0] * N   # intensitas terakhir tiap sensor
        self.valid = [False] * N       # apakah jarak sensor masuk akal
        self.active = []               # indeks sensor yang melihat garis
        self.pose_xy = None            # posisi robot dari /odom

        self.last_seen = None
        self.filtered_error = 0.0
        self.prev_filtered_error = 0.0
        self.last_error = 0.0
        self.last_turn = 0.0

        # State machine
        self.state = 'SEARCH'          # FOLLOW | COAST | SEARCH | REACQUIRE | FINISHED
        self.state_since = self.now()
        self.no_line_since = None
        self.search_dir = 1.0          # +1 = kiri, -1 = kanan
        self.count = 0
        self.t0 = None                 # waktu sim saat mulai bergerak
        self.reacquire_since = None

        # --- berlangganan ke 7 sensor IR ---
        for i in range(N):
            self.create_subscription(
                LaserScan, f'/ir/ir_{i}',
                lambda msg, i=i: self.on_ir(i, msg), 10)

        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

        self.create_timer(DT, self.control)

    # ------------------------------------------------------------------ #
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose_xy = (p.x, p.y)

    def on_ir(self, i, msg):
        if not msg.ranges:
            self.valid[i] = False
            return

        r = msg.ranges[0]
        valid = math.isfinite(r) and (msg.range_min <= r <= msg.range_max)
        self.valid[i] = valid

        if valid and msg.intensities:
            self.intensity[i] = msg.intensities[0]
        else:
            # Tidak ada pantulan -> anggap lantai terang, bukan garis.
            self.intensity[i] = 100.0

        self.last_seen = self.now()

    def line_centroid(self, threshold):
        """
        Hitung posisi garis dengan rata-rata berbobot intensitas.
        Bobot besar = intensitas rendah = permukaan hitam.
        Return (posisi -1..+1 atau None, total bobot).
        """
        total = 0.0
        moment = 0.0
        active = []

        for i in range(N):
            if not self.valid[i]:
                continue

            weight = (threshold - self.intensity[i]) / threshold
            if weight <= 0.0:
                continue
            weight = min(weight, 1.0)

            y = (i - (N - 1) / 2.0) * JARAK
            total += weight
            moment += weight * y
            active.append(i)

        self.active = active
        if total < 0.15:
            return None, total

        return moment / total, total

    def set_state(self, new_state):
        if new_state != self.state:
            self.get_logger().debug(f'{self.state}->{new_state}')
            self.state = new_state
            self.state_since = self.now()

    def publish_stop(self):
        self.pub.publish(Twist())

    # ------------------------------------------------------------------ #
    def control(self):
        kp = self.get_parameter('kp').value
        kd = self.get_parameter('kd').value
        speed = self.get_parameter('speed').value
        threshold = self.get_parameter('threshold').value
        max_turn = self.get_parameter('max_turn').value
        slow_gain = self.get_parameter('slow_gain').value
        search_turn = self.get_parameter('search_turn').value
        search_speed = self.get_parameter('search_speed').value
        alpha = self.get_parameter('alpha').value
        lost_grace = self.get_parameter('lost_grace').value
        reacquire_speed = self.get_parameter('reacquire_speed').value
        reacquire_time = self.get_parameter('reacquire_time').value
        finish_stop = self.get_parameter('finish_stop').value
        finish_x = self.get_parameter('finish_x').value
        finish_y = self.get_parameter('finish_y').value
        finish_half_x = self.get_parameter('finish_half_x').value
        finish_half_y = self.get_parameter('finish_half_y').value

        now = self.now()
        cmd = Twist()
        if self.t0 is None and self.last_seen is not None:
            self.t0 = now

        # Berhenti saat berada di kotak merah finish; otomatis reset jika dipindah jauh (mis. gz model ke start)
        if finish_stop and self.pose_xy is not None:
            rx, ry = self.pose_xy
            in_finish = (abs(rx - finish_x) <= finish_half_x and
                         abs(ry - finish_y) <= finish_half_y)
            if self.state == 'FINISHED':
                if math.hypot(rx - finish_x, ry - finish_y) > max(finish_half_x, finish_half_y) + 0.35:
                    self.no_line_since = None
                    self.reacquire_since = None
                    self.filtered_error = 0.0
                    self.prev_filtered_error = 0.0
                    self.last_error = 0.0
                    self.last_turn = 0.0
                    self.set_state('SEARCH')
                else:
                    self.publish_stop()
                    return
            elif in_finish:
                self.set_state('FINISHED')
                self.publish_stop()
                self.get_logger().info(
                    f'FINISH tercapai di ({rx:.2f}, {ry:.2f}) dalam '
                    f'{now - (self.t0 or now):.1f} s - robot berhenti')
                return

        # Tunggu data sensor pertama; jangan bergerak sebelum sensor siap.
        if self.last_seen is None:
            self.publish_stop()
            return
        if now - self.last_seen > 0.5:
            self.get_logger().warn('Data sensor IR timeout', throttle_duration_sec=2.0)
            self.publish_stop()
            return

        center, total = self.line_centroid(threshold)
        max_y = (N - 1) / 2.0 * JARAK

                # ---------------- Garis terlihat ----------------
        if center is not None:
            was_lost = (
                self.no_line_since is not None or
                self.state in ('SEARCH', 'REACQUIRE')
            )

            self.no_line_since = None

            err = center / max_y
            self.last_error = err
            self.filtered_error = (
                (1.0 - alpha) * self.filtered_error + alpha * err)
            derivative = (
                self.filtered_error - self.prev_filtered_error) / DT
            self.prev_filtered_error = self.filtered_error

            # Masuk REACQUIRE setelah garis ditemukan kembali
            if was_lost and self.state != 'REACQUIRE':
                self.reacquire_since = now
                self.set_state('REACQUIRE')

            elif self.state == 'REACQUIRE':
                if self.reacquire_since is None:
                    self.reacquire_since = now

                elif now - self.reacquire_since >= reacquire_time:
                    self.reacquire_since = None
                    self.set_state('FOLLOW')

            else:
                self.set_state('FOLLOW')

            # Perhitungan koreksi arah menggunakan PD
            if len(self.active) >= N - 1:
                turn = 0.0
                v = speed * 0.5
            else:
                turn = kp * self.filtered_error + kd * derivative
                turn = max(-max_turn, min(max_turn, turn))

                v = speed * (
                    1.0 - slow_gain *
                    min(abs(self.filtered_error), 1.0)
                )

            # Batasi kecepatan selama proses recovery
            if self.state == 'REACQUIRE':
                v = min(v, reacquire_speed)

            cmd.linear.x = v
            cmd.angular.z = turn
            self.last_turn = turn

        # ---------------- Garis hilang ----------------
        else:
            # Batalkan konfirmasi jika garis kembali hilang
            self.reacquire_since = None

            if self.no_line_since is None:
                self.no_line_since = now

            lost_for = now - self.no_line_since

            if lost_for < lost_grace:
                # Coast sebentar: pertahankan arah, jangan langsung berhenti.
                cmd.linear.x = speed * 0.7
                cmd.angular.z = self.last_turn * 1.0
                self.set_state('COAST')

            else:
                # Arah awal mengikuti sisi terakhir garis terlihat.
                if self.state != 'SEARCH':
                    self.search_dir = (
                        1.0 if self.last_error >= 0.0 else -1.0
                    )
                    self.state_since = now

                cmd.linear.x = search_speed
                cmd.angular.z = self.search_dir * search_turn
                self.set_state('SEARCH')

                # Balik arah bila terlalu lama tidak ketemu.
                if now - self.state_since > 1.5:
                    self.search_dir = -self.search_dir
                    self.state_since = now

        self.pub.publish(cmd)
        self.count += 1
        if self.count % 25 == 0:
            pola = ''.join('#' if i in self.active else '.' for i in reversed(range(N)))
            self.get_logger().info(
                f'{self.state:6s} [{pola}]  error={self.filtered_error:+.2f}  '
                f'bobot={total:.2f}  maju={cmd.linear.x:.3f}  putar={cmd.angular.z:+.2f}')


def main():
    rclpy.init()
    node = IRFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
