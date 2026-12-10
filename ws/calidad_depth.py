#!/usr/bin/env python3
"""
calidad_depth.py
================

Mide, sobre el tópico de profundidad alineada, durante N frames:
  - Tasa y jitter, a partir de la diferencia entre stamps CONSECUTIVOS
    (no depende de ningún offset de reloj).
  - % de píxeles sin dato (valor 0).
  - Ruido temporal: std por píxel en un parche central (mm), con la escena
    ESTÁTICA (apunta a la mesa, sin mover robot ni objetos).

Uso (una vez por condición, con el driver ya lanzado):
    python3 calidad_depth.py            # 300 frames
    python3 calidad_depth.py 500        # otro nº de frames
"""

import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image

TOPIC = '/xarm6/realsense/aligned_depth_to_color/image_raw'
WARMUP = 30
R = 20  # medio lado del parche central (px)


def resumen(stamps_ns, holes, patches):
    dt = np.diff(np.asarray(stamps_ns, dtype=np.float64)) * 1e-6  # ms
    print('\n=== Resultados ===')
    print(f'Frames medidos        : {len(stamps_ns)}')
    print(f'Tasa                  : {1000.0 / dt.mean():.2f} Hz')
    print(f'Periodo medio ± std   : {dt.mean():.1f} ± {dt.std():.1f} ms')
    print(f'Periodo máx           : {dt.max():.1f} ms')
    print(f'Píxeles sin dato      : {100 * np.mean(holes):.2f} %')
    stack = np.stack(patches).astype(np.float32)
    valid = (stack > 0).all(axis=0)
    if valid.sum() < 50:
        print('Ruido temporal        : sin datos suficientes en el parche '
              '(apunta a una superficie plana y estática)')
    else:
        noise = float(stack.std(axis=0)[valid].mean())  # mm (unidad 16UC1)
        print(f'Ruido temporal (std)  : {noise:.2f} mm '
              f'({int(valid.sum())} px válidos)')


class Calidad(Node):

    def __init__(self, n):
        super().__init__('calidad_depth')
        self.n = n
        self.seen = 0
        self.stamps, self.holes, self.patches = [], [], []
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, TOPIC, self.cb, qos)

    def cb(self, msg):
        self.seen += 1
        if self.seen <= WARMUP or len(self.stamps) >= self.n:
            return
        a = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
        h0, w0 = msg.height // 2, msg.width // 2
        self.stamps.append(msg.header.stamp.sec * 1_000_000_000
                           + msg.header.stamp.nanosec)
        self.holes.append(np.count_nonzero(a == 0) / a.size)
        self.patches.append(a[h0 - R:h0 + R, w0 - R:w0 + R].copy())


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    rclpy.init()
    node = Calidad(n)
    print(f'Midiendo {n} frames de {TOPIC} (tras {WARMUP} de calentamiento)...')
    try:
        while rclpy.ok() and len(node.stamps) < n:
            rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        pass
    if len(node.stamps) > 10:
        resumen(node.stamps, node.holes, node.patches)
    else:
        print('Muy pocos frames recibidos: ¿está el driver lanzado?')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
