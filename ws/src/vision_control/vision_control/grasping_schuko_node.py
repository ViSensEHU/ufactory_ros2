#!/usr/bin/env python3

import math
from collections import deque

import numpy as np

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from std_srvs.srv import Trigger

from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

from xarm_msgs.srv import MoveCartesian, GripperMove, SetInt16, SetInt16ById, SetFloat32


def wrap_half_turn(angle_rad):
    """Normaliza un ángulo a [-pi/2, pi/2): la pinza es simétrica cada 180 grados."""
    return (angle_rad + math.pi / 2.0) % math.pi - math.pi / 2.0


def mask_orientation(mask):
    """Orientación del eje largo de una máscara binaria.

    Devuelve (phi, aspect) o None:
      phi    -> ángulo del eje largo en la imagen, en rad, medido desde u (derecha)
                hacia v (abajo), en [-pi/2, pi/2).
      aspect -> relación eje largo / eje corto (1.0 = redondo).
    Usa momentos centrales, que es equivalente a un PCA de los píxeles.
    """
    m = cv2.moments(mask, binaryImage=True)
    if m['m00'] < 50:
        return None

    mu20 = m['mu20'] / m['m00']
    mu02 = m['mu02'] / m['m00']
    mu11 = m['mu11'] / m['m00']

    phi = 0.5 * math.atan2(2.0 * mu11, mu20 - mu02)

    root = math.sqrt(4.0 * mu11 ** 2 + (mu20 - mu02) ** 2)
    lam_major = 0.5 * (mu20 + mu02 + root)
    lam_minor = 0.5 * (mu20 + mu02 - root)
    if lam_minor <= 1e-6:
        return None

    return wrap_half_turn(phi), math.sqrt(lam_major / lam_minor)


class GraspingNode(Node):

    def __init__(self):
        super().__init__('grasping_node')

        # --------------------------------------------------
        # Estado del nodo
        # --------------------------------------------------
        self.active = False
        self.command_in_progress = False
        self.current_step = 0

        # --------------------------------------------------
        # Clientes del xArm
        # --------------------------------------------------
        self.motion_enable_client = self.create_client(SetInt16ById, '/xarm/motion_enable')
        self.mode_client = self.create_client(SetInt16, '/xarm/set_mode')
        self.state_client = self.create_client(SetInt16, '/xarm/set_state')

        self.move_client = self.create_client(MoveCartesian, '/xarm/set_position_aa')

        self.gripper_enable_client = self.create_client(SetInt16, '/xarm/set_gripper_enable')
        self.gripper_mode_client = self.create_client(SetInt16, '/xarm/set_gripper_mode')
        self.gripper_speed_client = self.create_client(SetFloat32, '/xarm/set_gripper_speed')
        self.gripper_client = self.create_client(GripperMove, '/xarm/set_gripper_position')

        # --------------------------------------------------
        # Profundidad de la pelota
        # --------------------------------------------------

        self.bridge = CvBridge()

        self.ball_u = None
        self.ball_v = None

        self.ball_depth_mm = None
        self.obj_mask = None
        self.object_height_mm = None
        self.target_depth_mm = None
        self.grasp_z_mm = 220.0 #inicializacion de bajar

        #self.ball_radius_mm = 10.0 #Vamos a reemplazarlo por diferencia de lectura de profundidades
        self.mask_sub = self.create_subscription(Image, '/schuko/mask', self.mask_callback, 10)


        # Parámetros de agarre (mismos valores que con el cubo; reajustar con
        # pruebas sobre el conector: ver --ros-args -p ...:=valor)
        self.declare_parameter('camera_to_gripper_mm', 130.0)
        self.declare_parameter('gripper_close_drop_mm', 10.7)
        self.declare_parameter('max_grasp_depth_mm', 30.0)
        self.camera_to_gripper_mm = self.get_parameter('camera_to_gripper_mm').value
        self.gripper_close_drop_mm = self.get_parameter('gripper_close_drop_mm').value
        self.max_grasp_depth_mm = self.get_parameter('max_grasp_depth_mm').value

        # Orientación de la pinza según el conector
        self.declare_parameter('orient_gripper', True)
        # Ángulo en la imagen del eje de cierre de la pinza (0 = horizontal, hacia u).
        self.declare_parameter('closing_axis_image_deg', 0.0)
        # Si el giro sale al revés, poner -1.0
        self.declare_parameter('rotation_sign', 1.0)
        # True: cierra a través del lado corto; False: cierra a lo largo del eje largo
        self.declare_parameter('grasp_across_minor_axis', True)
        # Por debajo de esta relación largo/corto el conector se considera "redondo"
        self.declare_parameter('min_aspect_ratio', 1.15)
        self.declare_parameter('max_rotation_deg', 90.0)
        self.declare_parameter('min_rotation_deg', 3.0)
        self.declare_parameter('rotation_speed', 30.0)
        self.declare_parameter('rotate_back', True)

        self.orient_gripper = self.get_parameter('orient_gripper').value
        self.closing_axis_image_rad = math.radians(self.get_parameter('closing_axis_image_deg').value)
        self.rotation_sign = float(self.get_parameter('rotation_sign').value)
        self.grasp_across_minor_axis = self.get_parameter('grasp_across_minor_axis').value
        self.min_aspect_ratio = self.get_parameter('min_aspect_ratio').value
        self.max_rotation_rad = math.radians(self.get_parameter('max_rotation_deg').value)
        self.min_rotation_rad = math.radians(self.get_parameter('min_rotation_deg').value)
        self.rotation_speed = self.get_parameter('rotation_speed').value
        self.rotate_back = self.get_parameter('rotate_back').value

        # Últimas orientaciones medidas (ángulo doble, para promediar mod 180 grados)
        self.orientation_samples = deque(maxlen=10)
        self.grasp_rotation_rad = 0.0

        self.center_sub = self.create_subscription(Point, '/schuko/center', self.center_callback, 10)
        self.depth_sub = self.create_subscription(Image, '/xarm6/realsense/aligned_depth_to_color/image_raw', self.depth_callback, 10)
        

        # --------------------------------------------------
        # Comunicación con la FSM
        # --------------------------------------------------
        self.transition_pub = self.create_publisher(String, '/fsm/transition', 10)
        self.start_srv = self.create_service(Trigger, '/grasping/start', self.start_callback)

        self.get_logger().info('GraspingNode iniciado. Esperando orden de la FSM.')


    def mask_callback(self, msg):
        m = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        self.obj_mask = (m > 127).astype(np.uint8)   # binario 0/1

        result = mask_orientation(self.obj_mask)
        if result is not None:
            phi, aspect = result
            self.orientation_samples.append((math.cos(2.0 * phi), math.sin(2.0 * phi), aspect))

    def estimate_grasp_rotation(self):
        """Giro (rad) de la pinza sobre su eje vertical para alinearse con el conector."""
        if not self.orient_gripper or len(self.orientation_samples) < 3:
            return 0.0

        c = float(np.mean([x[0] for x in self.orientation_samples]))
        sn = float(np.mean([x[1] for x in self.orientation_samples]))
        aspect = float(np.mean([x[2] for x in self.orientation_samples]))

        coherence = math.hypot(c, sn)   # 1 = todas las medidas coinciden
        phi = 0.5 * math.atan2(sn, c)

        self.get_logger().info(
            f'Orientación del conector: eje largo {math.degrees(phi):.1f} deg en imagen, '
            f'relación largo/corto {aspect:.2f}, coherencia {coherence:.2f}')

        if aspect < self.min_aspect_ratio or coherence < 0.7:
            self.get_logger().warn('Orientación poco fiable (conector casi redondo o medidas inestables): no se gira la pinza.')
            return 0.0

        # Al girar la herramienta +theta sobre su eje Z (la cámara mira en +Z),
        # la escena gira -theta en la imagen. Queremos que el eje de cierre (fijo
        # en la imagen) quede perpendicular (o paralelo) al eje largo.
        quarter = math.pi / 2.0 if self.grasp_across_minor_axis else 0.0
        theta = wrap_half_turn(phi + quarter - self.closing_axis_image_rad)
        theta *= self.rotation_sign

        theta = max(-self.max_rotation_rad, min(self.max_rotation_rad, theta))

        if abs(theta) < self.min_rotation_rad:
            return 0.0
        return theta

    def center_callback(self, msg):

        self.ball_u = int(msg.x)
        self.ball_v = int(msg.y)


    def depth_callback(self, msg):

        if self.ball_u is None:
            return

        try:
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

        except Exception as e:
            self.get_logger().error(f'Error leyendo profundidad: {e}')
            return

        h, w = depth_image.shape

        if (self.ball_u < 0 or self.ball_u >= w or self.ball_v < 0 or self.ball_v >= h):
            return

        obj = self.obj_mask
        if obj is None or obj.shape != depth_image.shape:
            return

        # 1) Z_arriba: mínimo (percentil bajo) sobre el objeto
        oind = np.where(obj > 0)
        z_obj = depth_image[oind]
        z_obj = z_obj[(z_obj > 0) & (z_obj < 2000)]
        if len(z_obj) == 0:
            return
        z_arriba = float(np.percentile(z_obj, 10))

        # 2) Z_fondo: mediana sobre el anillo exterior (fondo)
        obj_d = cv2.dilate(obj, np.ones((9, 9), np.uint8)) #dilatamos la mascara del objeto
        ring = (obj_d - obj) > 0 #unicamente los pixeles nuevos que aparecieron al dilatar
        rind = np.where(ring) #obtener las coordenadas donde ring=true
        z_bg = depth_image[rind] #obtener sus profundidades
        z_bg = z_bg[(z_bg > 0) & (z_bg < 2000)] #filtrar profundidades invalidas [0-2000] (mm)
        if len(z_bg) == 0: #comprobar que quedan datos
            return
        z_fondo = float(np.median(z_bg)) #mediana de todas las profundidades del anillo

        # 3) Altura y grasp_z (agarrar a media altura)
        self.object_height_mm = max(0.0, z_fondo - z_arriba)

        # Cuánto me adentro en el objeto desde su tope (en mm)
        # - objetos bajos: media altura
        # - objetos altos: máximo 55 mm desde el tope
        offset_desde_tope = min(
            self.object_height_mm / 2.0,
            self.max_grasp_depth_mm
        )
        self.get_logger().info(
            f"Gana: {'object_height_mm / 2' if self.object_height_mm / 2 <= self.max_grasp_depth_mm else 'max_grasp_depth_mm'}",
            throttle_duration_sec=1.0)

        # Profundidad de agarre = tope + adentro
        self.target_depth_mm = z_arriba + offset_desde_tope

        self.grasp_z_mm = (
            self.target_depth_mm
            - self.camera_to_gripper_mm
            - self.gripper_close_drop_mm
        )

        self.ball_depth_mm = self.object_height_mm

    def stop_depth_subscription(self):

        if self.depth_sub is not None:

            self.destroy_subscription(self.depth_sub)
            self.depth_sub = None

            self.get_logger().info('Depth subscription detenida.')


    def start_depth_subscription(self):

        if self.depth_sub is None:
            self.depth_sub = self.create_subscription(Image, '/xarm6/realsense/aligned_depth_to_color/image_raw', self.depth_callback, 10)
            self.get_logger().info('Depth subscription reanudada.')

    
    # ==================================================
    # INICIAR GRASPING
    # ==================================================

    def start_callback(self, request, response):
        if self.ball_depth_mm is None:

            response.success = False
            response.message = 'No hay medida de profundidad disponible.'

            return response

        self.stop_depth_subscription()
        
        self.get_logger().info(f'Profundidad detectada: {self.ball_depth_mm:.1f} mm')
        self.get_logger().info(f'Desplazamiento calculado: {self.grasp_z_mm:.1f} mm')
        
        if self.active:
            response.success = False
            response.message = 'El grasping ya está en ejecución.'
            return response

        self.grasp_rotation_rad = self.estimate_grasp_rotation()
        self.get_logger().info(f'Giro de pinza calculado: {math.degrees(self.grasp_rotation_rad):.1f} deg')

        self.active = True
        self.current_step = 0

        self.get_logger().info('Iniciando secuencia de grasping.')

        self.execute_next_step()

        response.success = True
        response.message = 'Secuencia de grasping iniciada.'
        return response

    # ==================================================
    # SECUENCIA DE OPERACIONES
    # ==================================================

    def execute_next_step(self):
        if not self.active or self.command_in_progress:
            return

        rot = self.grasp_rotation_rad
        rot_deg = math.degrees(rot)

        steps = [
            ('Habilitar movimiento', self.motion_enable_client, self.motion_enable_request()),
            ('Configurar modo del xArm', self.mode_client, self.mode_request(0)),
            ('Preparar estado del xArm', self.state_client, self.state_request(0)),
            ('Habilitar pinza', self.gripper_enable_client, self.int16_request(1)),
            ('Configurar modo de pinza', self.gripper_mode_client, self.int16_request(0)),
            ('Configurar velocidad de pinza', self.gripper_speed_client, self.float_request(1500.0)),
        ]

        if rot != 0.0:
            steps.append((f'Orientar pinza {rot_deg:.1f} deg', self.move_client, self.relative_rotation_request(rot)))

        steps += [
            (f'Bajar {self.grasp_z_mm:.1f} mm', self.move_client, self.relative_z_request(-self.grasp_z_mm)),
            ('Cerrar pinza', self.gripper_client, self.gripper_request(300.0)),
            (f'Subir {self.grasp_z_mm:.1f} mm', self.move_client, self.relative_z_request(self.grasp_z_mm)),
            ('Abrir pinza', self.gripper_client, self.gripper_request(700.0)),
        ]

        if rot != 0.0 and self.rotate_back:
            steps.append((f'Deshacer giro {-rot_deg:.1f} deg', self.move_client, self.relative_rotation_request(-rot)))

        if self.current_step >= len(steps):
            self.finish_grasping()
            return

        label, client, request = steps[self.current_step]

        if not client.service_is_ready():
            self.fail_grasping(f'Servicio no disponible: {client.srv_name}')
            return

        self.get_logger().info(f'Paso {self.current_step + 1}/{len(steps)}: {label}')

        self.command_in_progress = True
        future = client.call_async(request)
        future.add_done_callback(lambda f: self.step_callback(f, label))

    # ==================================================
    # RESPUESTA DE CADA OPERACIÓN
    # ==================================================

    def step_callback(self, future, label):
        self.command_in_progress = False

        if not self.active:
            return

        try:
            result = future.result()

            if result is None:
                self.fail_grasping(f'{label}: no se recibió respuesta.')
                return

            ret = getattr(result, 'ret', 0)

            if ret != 0:
                self.fail_grasping(f'{label}: el xArm devolvió ret={ret}.')
                return

            self.get_logger().info(f'{label}: operación completada.')

            self.current_step += 1
            self.execute_next_step()

        except Exception as e:
            self.fail_grasping(f'{label}: {e}')

    # ==================================================
    # CONSTRUCCIÓN DE PETICIONES
    # ==================================================

    def motion_enable_request(self):
        req = SetInt16ById.Request()
        req.id = 8
        req.data = 1
        return req

    def mode_request(self, mode):
        req = SetInt16.Request()
        req.data = int(mode)
        return req

    def state_request(self, state):
        req = SetInt16.Request()
        req.data = int(state)
        return req

    def int16_request(self, value):
        req = SetInt16.Request()
        req.data = int(value)
        return req

    def float_request(self, value):
        req = SetFloat32.Request()
        req.data = float(value)
        return req

    def relative_z_request(self, delta_z):
        req = MoveCartesian.Request()
        req.pose = [0.0, 0.0, float(delta_z), 0.0, 0.0, 0.0]
        req.speed = 50.0
        req.acc = 500.0
        req.mvtime = 0.0
        req.relative = True
        req.is_tool_coord = False
        req.wait = True
        return req

    def relative_rotation_request(self, delta_rad):
        # Giro relativo sobre el eje Z de la herramienta (pinza mirando abajo => eje vertical).
        # set_position_aa: orientación como vector eje-ángulo en rad.
        req = MoveCartesian.Request()
        req.pose = [0.0, 0.0, 0.0, 0.0, 0.0, float(delta_rad)]
        req.speed = float(self.rotation_speed)
        req.acc = 500.0
        req.mvtime = 0.0
        req.relative = True
        req.is_tool_coord = True
        req.wait = True
        return req

    def gripper_request(self, position):
        req = GripperMove.Request()
        req.pos = float(position)
        req.wait = True
        return req

    # ==================================================
    # FINALIZACIÓN
    # ==================================================

    def finish_grasping(self):
        self.active = False

        # self.start_depth_subscription()

        self.get_logger().info('Grasping completado correctamente.')

        msg = String()
        msg.data = 'GRASPING_COMPLETE'
        self.transition_pub.publish(msg)

    def fail_grasping(self, reason):
        self.active = False
        self.command_in_progress = False

        self.get_logger().error(f'Grasping fallido: {reason}')

        msg = String()
        msg.data = 'GRASPING_FAILED'
        self.transition_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GraspingNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
