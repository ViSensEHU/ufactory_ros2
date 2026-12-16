#!/usr/bin/env python3
"""
altura_agarre.py
================

Replica EXACTAMENTE el cálculo de altura y de descenso de grasping_node.py
(vision_control), pero durante N frames, para comparar con el pipeline ON y
OFF cuánto cambia el valor que usa el agarre.

Cálculo (igual que en grasping_node.depth_callback):
  z_arriba = percentil 10 de la profundidad sobre la máscara del objeto
             (solo píxeles con 0 < z < 2000 mm)
  z_fondo  = mediana de la profundidad en el anillo de 9x9 alrededor de la
             máscara (dilatar 9x9 menos la máscara)
  altura   = z_fondo - z_arriba
  grasp_z  = (z_arriba + min(altura/2, MAX_GRASP_DEPTH))
             - CAMERA_TO_GRIPPER - GRIPPER_CLOSE_DROP

Requisitos:
  - Driver de la cámara y green_filter_node lanzados (publica /green_ball/mask).
  - Objeto y cámara QUIETOS durante la medida.
  - Mismas constantes que tu nodo (abajo). Si las cambias en grasping_node.py,
    cámbialas aquí también.

Uso (una vez por condición: pipeline OFF y pipeline ON, sin mover nada):
    python3 altura_agarre.py
    python3 altura_agarre.py 300        # nº de frames
"""

import sys

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

DEPTH_TOPIC = '/xarm6/realsense/aligned_depth_to_color/image_raw'
MASK_TOPIC = '/green_ball/mask'

# Mismas constantes que grasping_node.py
CAMERA_TO_GRIPPER_MM = 130.0
GRIPPER_CLOSE_DROP_MM = 10.7
MAX_GRASP_DEPTH_MM = 30.0

WARMUP = 30


def calcula(depth_image, obj):
    """Misma lógica que grasping_node.depth_callback. Devuelve None si no hay datos."""
    oind = np.where(obj > 0)
    z_obj = depth_image[oind]
    z_obj = z_obj[(z_obj > 0) & (z_obj < 2000)]
    if len(z_obj) == 0:
        return None
    z_arriba = float(np.percentile(z_obj, 10))

    obj_d = cv2.dilate(obj, np.ones((9, 9), np.uint8))
    ring = (obj_d - obj) > 0
    rind = np.where(ring)
    z_bg = depth_image[rind]
    z_bg = z_bg[(z_bg > 0) & (z_bg < 2000)]
    if len(z_bg) == 0:
        return None
    z_fondo = float(np.median(z_bg))

    altura = z_fondo - z_arriba
    offset = min(altura / 2.0, MAX_GRASP_DEPTH_MM)
    target = z_arriba + offset
    grasp_z = target - CAMERA_TO_GRIPPER_MM - GRIPPER_CLOSE_DROP_MM

    n_obj = int((obj > 0).sum())
    sin_dato_obj = 100.0 * np.count_nonzero(depth_image[oind] == 0) / max(n_obj, 1)
    sin_dato_ring = 100.0 * np.count_nonzero(depth_image[rind] == 0) / max(len(rind[0]), 1)
    return z_arriba, z_fondo, altura, grasp_z, sin_dato_obj, sin_dato_ring


class Altura(Node):

    def __init__(self, n):
        super().__init__('altura_agarre')
        self.n = n
        self.bridge = CvBridge()
        self.obj = None
        self.seen = 0
        self.res = []
        self.create_subscription(Image, MASK_TOPIC, self.on_mask, 10)
        self.create_subscription(Image, DEPTH_TOPIC, self.on_depth, 10)

    def on_mask(self, msg):
        m = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        self.obj = (m > 127).astype(np.uint8)

    def on_depth(self, msg):
        if self.obj is None:
            return
        self.seen += 1
        if self.seen <= WARMUP or len(self.res) >= self.n:
            return
        d = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        if self.obj.shape != d.shape:
            return
        r = calcula(d, self.obj)
        if r is not None:
            self.res.append(r)


def resumen(res):
    a = np.asarray(res, dtype=np.float64)
    nombres = [
        ('z_arriba (techo del objeto)', 'mm'),
        ('z_fondo (anillo)', 'mm'),
        ('altura = z_fondo - z_arriba', 'mm'),
        ('grasp_z (descenso calculado)', 'mm'),
        ('sin dato en la máscara', '%'),
        ('sin dato en el anillo', '%'),
    ]
    print(f'\n=== Resultados ({len(a)} frames) ===')
    for i, (name, unit) in enumerate(nombres):
        col = a[:, i]
        print(f'{name:<32}{col.mean():9.2f} ± {col.std():5.2f} {unit}   '
              f'[min {col.min():.2f}, max {col.max():.2f}]')


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 200
    rclpy.init()
    node = Altura(n)
    print(f'Esperando máscara ({MASK_TOPIC}) y profundidad...')
    try:
        while rclpy.ok() and len(node.res) < n:
            rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        pass
    if len(node.res) > 10:
        resumen(node.res)
    else:
        print('Pocos datos: ¿está green_filter_node lanzado y detecta el objeto? '
              '(ros2 topic hz /green_ball/mask)')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
