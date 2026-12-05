#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

N = 7           # jumlah sensor (harus sama dengan tambah_ir.py)
JARAK = 0.0233   # jarak antar sensor (m)


class IRFollower(Node):
    def __init__(self):
        super().__init__('ir_follower')

        self.declare_parameter('finish_stop', False)   # True = berhenti di zona finish
        self.declare_parameter('kp', 0.6)            # seberapa galak memutar
        self.declare_parameter('speed', 0.70)        # kecepatan maju (m/s)
        self.declare_parameter('threshold', 55.0)    # intensitas di bawah ini = garis
        self.declare_parameter('max_turn', 1.0)      # putaran maksimum (rad/s)
        self.declare_parameter('search_turn', 0.5)   # putaran saat mencari garis (rad/s)
        self.declare_parameter('slow_gain', 0.0)      # 0 = tidak melambat di belokan
        self.declare_parameter('search_speed', 0.5)   # kecepatan maju saat garis hilang (m/s)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.on_line = [False] * N    # True = sensor ke-i sedang di atas garis
        self.got = [False] * N        # sudah pernah menerima data?
        for i in range(N):
            self.create_subscription(
                LaserScan, f'/ir/ir_{i}',
                lambda msg, i=i: self.on_ir(i, msg), 10)

        self.create_timer(0.01, self.control)   # kontrol 50 kali per detik
        self.last_error = 0.0
        self.all_dark = 0
        self.count = 0

    def on_ir(self, i, msg):
        thr = self.get_parameter('threshold').value
        self.got[i] = True
        if not msg.ranges:
            self.on_line[i] = False
            return
        r = msg.ranges[0]
        # sinar harus mengenai permukaan (tidak lepas ke udara)
        hit = msg.range_min <= r < msg.range_max
        inten = msg.intensities[0] if msg.intensities else 100.0
        self.on_line[i] = hit and inten < thr

    def control(self):
        if not all(self.got):
            return   # tunggu sampai semua sensor aktif

        kp = self.get_parameter('kp').value
        speed = self.get_parameter('speed').value
        max_turn = self.get_parameter('max_turn').value
        search = self.get_parameter('search_turn').value
        slow_gain = self.get_parameter('slow_gain').value
        search_speed = self.get_parameter('search_speed').value
        finish_stop = self.get_parameter('finish_stop').value

        aktif = [i for i in range(N) if self.on_line[i]]
        cmd = Twist()
        if len(aktif) < N:
            self.all_dark = 0

        if not aktif:
            # GARIS HILANG: tetap maju sambil berbelok ke sisi garis terakhir terlihat
            s = min(search, max_turn)
            cmd.linear.x = search_speed
            cmd.angular.z = -s if self.last_error > 0 else s
            status = 'HILANG'
            error = self.last_error
        elif len(aktif) == N and finish_stop and self.all_dark >= 15:
            # ZONA FINISH: semua sensor gelap cukup lama -> berhenti
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            status = 'SELESAI'
            error = 0.0
        elif len(aktif) == N:
            self.all_dark += 1
            # SEMUA SENSOR GELAP (garis melintang): lurus pelan
            cmd.linear.x = speed * 0.5
            status = 'LURUS'
            error = 0.0
        else:
            # GARIS ADA: posisi rata-rata sensor yang gelap
            y = sum((i - (N - 1) / 2) * JARAK for i in aktif) / len(aktif)  # + = kiri
            error = -y / ((N - 1) / 2 * JARAK)   # -1..+1, positif = garis di kanan
            self.last_error = error

            turn = -kp * error                   # garis di kanan -> belok kanan
            turn = max(-max_turn, min(max_turn, turn))
            cmd.angular.z = turn
            cmd.linear.x = speed * (1.0 - slow_gain * min(abs(error), 1.0))
            status = 'IKUT'

        self.pub.publish(cmd)

        self.count += 1
        if self.count % 25 == 0:   # laporan tiap setengah detik
            pola = ''.join('#' if b else '.' for b in reversed(self.on_line))
            self.get_logger().info(
                f'{status:6s} [{pola}]  error={error:+.2f}  '
                f'maju={cmd.linear.x:.3f}  putar={cmd.angular.z:+.2f}')


def main():
    rclpy.init()
    node = IRFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())   # perintah berhenti saat program ditutup
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
