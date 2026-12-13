
#!/usr/bin/env python3

import rospy
import numpy as np
import re
import threading

from std_msgs.msg import String, Int32
from sensor_msgs.msg import PointCloud, CameraInfo, ChannelFloat32
from geometry_msgs.msg import Point32

class PinCoordinateTransform:

    def __init__(self):

        rospy.init_node('pin_coordinate_transform')

        # ==========================================
        # PARAMETROS
        # ==========================================

        self.pin_plane_offset = rospy.get_param(
            '~pin_plane_offset',
            0.010
        )

        self.camera_frame = rospy.get_param(
            '~camera_frame',
            'camera_optical_frame'
        )

        self.expected_count = None

        # ==========================================
        # DADOS RECEBIDOS
        # ==========================================

        self.camera_matrix = None
        self.tag_matrix = None
        self.pending_centers = None

        self.lock = threading.Lock()

        # ==========================================
        # PUBLISHER
        # ==========================================

        self.coordinates_pub = rospy.Publisher(
            '/pins/camera_coordinates',
            PointCloud,
            queue_size=1
        )

        # ==========================================
        # SUBSCRIBERS
        # ==========================================

        rospy.Subscriber(
            '/camera/camera_info',
            CameraInfo,
            self.camera_info_callback,
            queue_size=1
        )

        rospy.Subscriber(
            '/tag_pose_string',
            String,
            self.tag_callback,
            queue_size=1
        )

        rospy.Subscriber(
            '/hough_circles/centers',
            PointCloud,
            self.centers_callback,
            queue_size=1
        )

        rospy.Subscriber(
            '/hough_circles/request',
            Int32,
            self.request_callback,
            queue_size=1
        )
        
        rospy.loginfo("Pin Coordinate Transform iniciado.")
        rospy.loginfo("Aguardando dados da camera, AprilTag e Hough.")

    # ==============================================
    # RECEBER QUANTIDADE SOLICITADA
    # ==============================================

    def request_callback(self, msg):

        with self.lock:
            self.expected_count = msg.data

        rospy.loginfo(
            "Quantidade de alfinetes solicitada: %d",
            self.expected_count
        )

        self.try_transform()
    
    # ==============================================
    # CAMERA INFO
    # ==============================================

    def camera_info_callback(self, msg):

        K = np.array(
            msg.K,
            dtype=float
        ).reshape(3, 3)

        with self.lock:
            self.camera_matrix = K

        self.try_transform()

    # ==============================================
    # PARSE DA MATRIZ APRILTAG
    # ==============================================

    def parse_tag_matrix(self, text):

        matrix_text = re.search(
            r'T_camera_tag:\s*(.*)',
            text,
            re.DOTALL
        )

        if not matrix_text:
            raise ValueError(
                "Cabecalho T_camera_tag nao encontrado."
            )

        values = re.findall(
            r'[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?',
            matrix_text.group(1)
        )

        if len(values) != 16:
            raise ValueError(
                "Matriz da AprilTag nao possui 16 valores."
            )

        T = np.array(
            [float(v) for v in values],
            dtype=float
        ).reshape(4, 4)

        return T

    def tag_callback(self, msg):

        try:

            T = self.parse_tag_matrix(msg.data)

            with self.lock:
                self.tag_matrix = T

            self.try_transform()

        except (ValueError, TypeError) as error:

            rospy.logerr(
                "Erro ao interpretar matriz AprilTag: %s",
                error
            )

    # ==============================================
    # CENTROS DOS ALFINETES
    # ==============================================

    def centers_callback(self, msg):

        with self.lock:
            self.pending_centers = msg

        rospy.loginfo(
            "Recebidos %d centros de alfinetes.",
            len(msg.points)
        )

        self.try_transform()

    # ==============================================
    # NUMERACAO DOS ALFINETES
    # ==============================================

    def order_pins(self, points, expected_count):

        if len(points) < expected_count:
            raise ValueError(
                "Quantidade insuficiente de alfinetes."
            )

        remaining = list(range(len(points)))
        ordered = []

        # ==========================================
        # ID 0: PONTO MAIS PROXIMO DO EIXO +X
        # ==========================================

        first = min(
            remaining,
            key=lambda i: (
                abs(points[i][1]),
                -points[i][0]
            )
        )

        ordered.append(first)
        remaining.remove(first)

        rospy.loginfo(
            "Alfinete ID 0 selecionado: X=%.4f Y=%.4f",
            points[first][0],
            points[first][1]
        )

        # ==========================================
        # ID 1: DOIS MAIS PROXIMOS, MAIOR Y
        # ==========================================

        current = points[first]

        candidates = sorted(
            remaining,
            key=lambda i: np.linalg.norm(
                points[i][:2] - current[:2]
            )
        )[:2]

        if len(candidates) == 2:

            second = max(
                candidates,
                key=lambda i: points[i][1]
            )

        else:

            second = candidates[0]

        ordered.append(second)
        remaining.remove(second)

        rospy.loginfo(
            "Alfinete ID 1 selecionado: X=%.4f Y=%.4f",
            points[second][0],
            points[second][1]
        )

        # ==========================================
        # DEMAIS IDS: VIZINHO MAIS PROXIMO
        # ==========================================

        while len(ordered) < expected_count:

            current = points[ordered[-1]]

            next_pin = min(
                remaining,
                key=lambda i: np.linalg.norm(
                    points[i][:2] - current[:2]
                )
            )

            ordered.append(next_pin)
            remaining.remove(next_pin)

            pin_id = len(ordered) - 1

            rospy.loginfo(
                "Alfinete ID %d selecionado: X=%.4f Y=%.4f",
                pin_id,
                points[next_pin][0],
                points[next_pin][1]
            )

        return ordered

    # ==============================================
    # TRANSFORMACAO DOS PONTOS
    # ==============================================

    def calculate_pin_coordinates(self, centers, T, K):

        R = T[0:3, 0:3]
        t = T[0:3, 3]

        # ==========================================
        # PLANO DOS ALFINETES
        # ==========================================

        offset = np.array([
            0.0,
            0.0,
            self.pin_plane_offset
        ])

        P0 = t + R @ offset

        n = R @ np.array([
            0.0,
            0.0,
            1.0
        ])

        # ==========================================
        # MATRIZ INVERSA DA CAMERA
        # ==========================================

        K_inv = np.linalg.inv(K)

        pin_coordinates_camera = []
        pin_coordinates_tag = []

        for point in centers.points:

            u = point.x
            v = point.y

            pixel = np.array([
                u,
                v,
                1.0
            ])

            direction = K_inv @ pixel

            denominator = np.dot(n, direction)

            if abs(denominator) < 1e-9:

                rospy.logwarn(
                    "Raio paralelo ao plano. Ponto ignorado."
                )

                continue

            lam = np.dot(n, P0) / denominator

            if lam <= 0:

                rospy.logwarn(
                    "Intersecao atras da camera. Ponto ignorado."
                )

                continue

            P_camera = lam * direction

            # Converter temporariamente para AprilTag
            P_tag = R.T @ (P_camera - t)

            pin_coordinates_camera.append(P_camera)
            pin_coordinates_tag.append(P_tag)

        return (
            np.array(pin_coordinates_camera),
            np.array(pin_coordinates_tag)
        )

    # ==============================================
    # PROCESSAMENTO DOS DADOS
    # ==============================================

    def try_transform(self):

        with self.lock:

            if self.camera_matrix is None:
                return

            if self.tag_matrix is None:
                return

            if self.pending_centers is None:
                return

            if self.expected_count is None:
                return

            K = self.camera_matrix.copy()
            T = self.tag_matrix.copy()
            centers = self.pending_centers
            expected_count = self.expected_count

            # Evita processar novamente a mesma aquisicao
            self.pending_centers = None

        try:

            coordinates_camera, coordinates_tag = (
                self.calculate_pin_coordinates(
                    centers,
                    T,
                    K
                )
            )

            if len(coordinates_camera) != expected_count:

                raise ValueError(
                    "Quantidade de pontos validos diferente da solicitada. "
                    "Esperados: {}, encontrados: {}".format(
                        expected_count,
                        len(coordinates_camera)
                    )
                )

            # ======================================
            # ORDENAR E NUMERAR
            # ======================================

            ordered_indices = self.order_pins(
                coordinates_tag,
                expected_count
            )

            # ======================================
            # MONTAR MENSAGEM DE SAIDA
            # ======================================

            output = PointCloud()

            output.header.stamp = rospy.Time.now()
            output.header.frame_id = self.camera_frame

            id_channel = ChannelFloat32()
            id_channel.name = 'id'

            for pin_id, index in enumerate(ordered_indices):

                P = coordinates_camera[index]

                point = Point32()

                point.x = float(P[0])
                point.y = float(P[1])
                point.z = float(P[2])

                output.points.append(point)
                id_channel.values.append(float(pin_id))

            output.channels.append(id_channel)

            self.coordinates_pub.publish(output)

            rospy.loginfo(
                "Transformacao concluida: %d alfinetes numerados.",
                len(output.points)
            )

            for pin_id, index in enumerate(ordered_indices):

                P = coordinates_camera[index]

                rospy.loginfo(
                    "ID %d: X=%.4f Y=%.4f Z=%.4f m",
                    pin_id,
                    P[0],
                    P[1],
                    P[2]
                )

            # Liberar quantidade para nova solicitacao
            with self.lock:
                self.expected_count = None

        except Exception as error:

            rospy.logerr(
                "Erro na transformacao: %s",
                error
            )


if __name__ == '__main__':

    try:

        node = PinCoordinateTransform()

        rospy.spin()

    except rospy.ROSInterruptException:

        pass

