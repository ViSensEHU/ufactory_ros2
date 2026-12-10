#!/usr/bin/env python3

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
        self.grasp_z_mm = 220.0 #inicializacion de bajar

        #self.ball_radius_mm = 10.0 #Vamos a reemplazarlo por diferencia de lectura de profundidades
        self.mask_sub = self.create_subscription(Image, '/green_ball/mask', self.mask_callback, 10)


        self.camera_to_gripper_mm = 130.0 #antes 120, ahora ajustado a 130 tras las pruebas (bajaba demasiado)
        self.gripper_close_drop_mm = 10.7
        self.max_grasp_depth_mm = 30.0 #para no chocar con el objeto solo bajar el largo de la pinza desde el 'techo' del objeto

        self.center_sub = self.create_subscription(Point, '/green_ball/center', self.center_callback, 10)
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
        self.object_height_mm = z_fondo - z_arriba

        # Cuánto me adentro en el objeto desde su tope (en mm)
        # - objetos bajos: media altura
        # - objetos altos: máximo 55 mm desde el tope
        offset_desde_tope = min(
            self.object_height_mm / 2.0,
            self.max_grasp_depth_mm
        )
        self.get_logger().info(f"Gana: {'object_height_mm / 2' if self.object_height_mm / 2 <= self.max_grasp_depth_mm else 'max_grasp_depth_mm'}")

        # Profundidad de agarre = tope + adentro
        self.target_depth_mm = z_arriba + offset_desde_tope

        self.grasp_z_mm = (
            self.target_depth_mm
            - self.camera_to_gripper_mm
            - self.gripper_close_drop_mm
        )

        self.ball_depth_mm = self.object_height_mm
        '''
        roi_radius = 2

        u_min = max(0, self.ball_u - roi_radius)
        u_max = min(w, self.ball_u + roi_radius + 1)

        v_min = max(0, self.ball_v - roi_radius)
        v_max = min(h, self.ball_v + roi_radius + 1)

        roi = depth_image[v_min:v_max, u_min:u_max]

        valid_depths = roi[roi > 0]

        if len(valid_depths) == 0:
            return

        self.ball_depth_mm = float(np.mean(valid_depths))


        # ==================================================
        # FORMULA GEOMETRICA DE DESCENSO
        # ==================================================
        # Z_medido         = distancia camara -> punto mas cercano de la pelota
        # Z_centro_pelota  = Z_medido + R (el centro esta R mas alla del borde)
        # Pinza (centro)   = a D = CAMERA_TO_GRIPPER_MM por debajo de la camara
        # Al cerrarse,     = baja GRIPPER_CLOSE_DROP_MM adicional
        #
        # Para que la pinza termine en el centro de la pelota despues del cierre:
        #   bajada = Z_centro_pelota - D - bajada_cierre
        #          = Z_medido + R - D - bajada_cierre
        #
        # Con valores calibrados: bajada = Z_medido + 15 - 120 - 10.7
        #                                    = Z_medido - 115.7
        self.grasp_z_mm = (
            self.ball_depth_mm
            + self.ball_radius_mm
            - self.camera_to_gripper_mm
            - self.gripper_close_drop_mm
            #+ self.DEPTH_BIAS_MM
        )

        
        self.get_logger().info(
            f'ball_depth_raw={self.ball_depth_mm:.2f} mm | '
            f'ROI std?{np.std(valid_depths):.2f} mm | '
            f'b-.valid={len(valid_depths)}/{roi.size}'
        )
    
        

        #
        # Relación obtenida experimentalmente:
        # 350 mm -> 220 mm
        #

        #self.grasp_z_mm = 0.6286 * self.ball_depth_mm
        '''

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

        steps = [
            ('Habilitar movimiento', self.motion_enable_client, self.motion_enable_request()),
            ('Configurar modo del xArm', self.mode_client, self.mode_request(0)),
            ('Preparar estado del xArm', self.state_client, self.state_request(0)),
            ('Habilitar pinza', self.gripper_enable_client, self.int16_request(1)),
            ('Configurar modo de pinza', self.gripper_mode_client, self.int16_request(0)),
            ('Configurar velocidad de pinza', self.gripper_speed_client, self.float_request(1500.0)),
            (f'Bajar {self.grasp_z_mm:.1f} mm', self.move_client, self.relative_z_request(-self.grasp_z_mm)),
            ('Cerrar pinza', self.gripper_client, self.gripper_request(300.0)),
            (f'Subir {self.grasp_z_mm:.1f} mm', self.move_client, self.relative_z_request(self.grasp_z_mm)),
            ('Abrir pinza', self.gripper_client, self.gripper_request(700.0)),
        ]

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
