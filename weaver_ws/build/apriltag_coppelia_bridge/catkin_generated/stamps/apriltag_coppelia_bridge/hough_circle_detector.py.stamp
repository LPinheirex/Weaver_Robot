
#!/usr/bin/env python3

import rospy
import cv2
import numpy as np
import threading

from sensor_msgs.msg import Image, PointCloud
from geometry_msgs.msg import Point32
from std_msgs.msg import Int32, Bool
from cv_bridge import CvBridge, CvBridgeError


class HoughCircleDetector:

    def __init__(self):

        rospy.init_node('hough_circle_detector')

        self.bridge = CvBridge()

        # ==========================================
        # PARAMETROS DA MASCARA CENTRAL
        # ==========================================

        self.mask_radius = rospy.get_param('~mask_radius', 65)
        self.mask_feather = rospy.get_param('~mask_feather', 15)

        # ==========================================
        # PARAMETROS DO FILTRO VERMELHO (HSV)
        # ==========================================

        self.hue1_min = rospy.get_param('~hue1_min', 0)
        self.hue1_max = rospy.get_param('~hue1_max', 10)

        self.hue2_min = rospy.get_param('~hue2_min', 170)
        self.hue2_max = rospy.get_param('~hue2_max', 180)

        self.sat_min = rospy.get_param('~sat_min', 80)
        self.val_min = rospy.get_param('~val_min', 50)

        # ==========================================
        # PARAMETROS DO HOUGH CIRCLES
        # ==========================================

        self.dp = rospy.get_param('~dp', 1.2)
        self.min_dist = rospy.get_param('~min_dist', 2)
        self.param1 = rospy.get_param('~param1', 25)
        self.param2 = rospy.get_param('~param2', 5)
        self.min_radius = rospy.get_param('~min_radius', 1)
        self.max_radius = rospy.get_param('~max_radius', 5)

        self.blur_size = rospy.get_param('~blur_size', 9)

        # ==========================================
        # PARAMETROS DA AQUISICAO
        # ==========================================

        self.stable_frames_required = rospy.get_param(
            '~stable_frames',
            5
        )

        self.expected_count = None
        self.stable_count = 0
        self.acquisition_lock = threading.Lock()

        # ==========================================
        # PUBLISHERS
        # ==========================================

        self.image_pub = rospy.Publisher(
            '/hough_circles/image',
            Image,
            queue_size=1
        )

        self.processed_image_pub = rospy.Publisher(
            '/hough_circles/processed_image',
            Image,
            queue_size=1
        )

        self.centers_pub = rospy.Publisher(
            '/hough_circles/centers',
            PointCloud,
            queue_size=1
        )

        self.done_pub = rospy.Publisher(
            '/hough_circles/done',
            Bool,
            queue_size=1,
            latch=True
        )

        # ==========================================
        # SUBSCRIBERS
        # ==========================================

        self.image_sub = rospy.Subscriber(
            '/camera/image_raw',
            Image,
            self.image_callback,
            queue_size=1
        )

        self.request_sub = rospy.Subscriber(
            '/hough_circles/request',
            Int32,
            self.request_callback,
            queue_size=1
        )

        rospy.loginfo("Hough Circle Detector iniciado.")
        rospy.loginfo(
            "Estabilidade exigida: %d imagens consecutivas.",
            self.stable_frames_required
        )

    # ==============================================
    # SOLICITACAO DE AQUISICAO
    # ==============================================

    def request_callback(self, msg):

        requested_count = msg.data

        with self.acquisition_lock:

            if requested_count <= 0:

                self.expected_count = None
                self.stable_count = 0

                self.done_pub.publish(Bool(data=False))

                rospy.loginfo("Aquisicao cancelada.")
                return

            self.expected_count = requested_count
            self.stable_count = 0

            self.done_pub.publish(Bool(data=False))

            rospy.loginfo(
                "Nova aquisicao solicitada. Alfinetes esperados: %d",
                self.expected_count
            )

    # ==============================================
    # MASCARA CENTRAL
    # ==============================================

    def apply_center_mask(self, image):

        height, width = image.shape[:2]

        cx = width // 2
        cy = height // 2

        mask = np.zeros(
            (height, width),
            dtype=np.uint8
        )

        cv2.circle(
            mask,
            (cx, cy),
            self.mask_radius,
            255,
            -1
        )

        feather = max(1, self.mask_feather)
        kernel_size = 2 * feather + 1

        mask = cv2.GaussianBlur(
            mask,
            (kernel_size, kernel_size),
            0
        )

        alpha = mask.astype(np.float32) / 255.0

        result = image.astype(np.float32) * (
            1.0 - alpha[:, :, np.newaxis]
        )

        return result.astype(np.uint8)

    # ==============================================
    # FILTRO VERMELHO
    # ==============================================

    def red_filter(self, frame):

        hsv = cv2.cvtColor(
            frame,
            cv2.COLOR_BGR2HSV
        )

        lower_red1 = np.array([
            self.hue1_min,
            self.sat_min,
            self.val_min
        ])

        upper_red1 = np.array([
            self.hue1_max,
            255,
            255
        ])

        lower_red2 = np.array([
            self.hue2_min,
            self.sat_min,
            self.val_min
        ])

        upper_red2 = np.array([
            self.hue2_max,
            255,
            255
        ])

        mask1 = cv2.inRange(
            hsv,
            lower_red1,
            upper_red1
        )

        mask2 = cv2.inRange(
            hsv,
            lower_red2,
            upper_red2
        )

        red_mask = cv2.bitwise_or(
            mask1,
            mask2
        )

        red_image = cv2.bitwise_and(
            frame,
            frame,
            mask=red_mask
        )

        return red_image, red_mask

    # ==============================================
    # VALIDACAO E PUBLICACAO DOS CENTROS
    # ==============================================

    def process_acquisition(self, circles):

        with self.acquisition_lock:

            # Nenhuma aquisicao solicitada
            if self.expected_count is None:
                return

            detected_count = len(circles)

            # Verifica se a quantidade esta correta
            if detected_count == self.expected_count:

                self.stable_count += 1

                rospy.loginfo_throttle(
                    1.0,
                    "Quantidade correta: %d/%d. Estabilidade: %d/%d",
                    detected_count,
                    self.expected_count,
                    self.stable_count,
                    self.stable_frames_required
                )

            else:

                self.stable_count = 0

                rospy.loginfo_throttle(
                    1.0,
                    "Aguardando %d alfinetes. Detectados: %d",
                    self.expected_count,
                    detected_count
                )

            # Verifica se a quantidade permaneceu correta
            if self.stable_count < self.stable_frames_required:
                return

            # Monta a mensagem com todos os centros
            centers_msg = PointCloud()
            centers_msg.header.stamp = rospy.Time.now()
            centers_msg.header.frame_id = "camera_pixels"

            for x, y, radius in circles:

                point = Point32()
                point.x = float(x)
                point.y = float(y)
                point.z = float(radius)

                centers_msg.points.append(point)

            # Publica todos os centros em uma unica mensagem
            self.centers_pub.publish(centers_msg)

            # Finaliza a aquisicao
            self.expected_count = None
            self.stable_count = 0

            self.done_pub.publish(Bool(data=True))

            rospy.loginfo(
                "Aquisicao concluida. %d alfinetes publicados.",
                len(centers_msg.points)
            )

    # ==============================================
    # PROCESSAMENTO DA IMAGEM
    # ==============================================

    def image_callback(self, msg):

        try:

            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            # Aplica mascara central na imagem original
            frame_masked = self.apply_center_mask(frame)

            # Extrai somente a cor vermelha
            red_image, red_mask = self.red_filter(
                frame_masked
            )

            # Suavizacao da mascara binaria
            if self.blur_size % 2 == 0:
                blur_size = self.blur_size + 1
            else:
                blur_size = self.blur_size

            red_mask = cv2.GaussianBlur(
                red_mask,
                (blur_size, blur_size),
                0
            )

            # Publica imagem colorida somente com vermelho
            processed_msg = self.bridge.cv2_to_imgmsg(
                red_image,
                encoding='bgr8'
            )

            processed_msg.header = msg.header

            self.processed_image_pub.publish(
                processed_msg
            )

            # ======================================
            # HOUGH CIRCLES
            # ======================================

            circles = cv2.HoughCircles(
                red_mask,
                cv2.HOUGH_GRADIENT,
                dp=self.dp,
                minDist=self.min_dist,
                param1=self.param1,
                param2=self.param2,
                minRadius=self.min_radius,
                maxRadius=self.max_radius
            )

            detected_circles = []

            if circles is not None:

                circles = np.around(
                    circles[0, :]
                ).astype(int)

                for x, y, radius in circles:

                    detected_circles.append(
                        (int(x), int(y), int(radius))
                    )

                    cv2.circle(
                        frame,
                        (int(x), int(y)),
                        int(radius),
                        (0, 255, 0),
                        2
                    )

                    cv2.circle(
                        frame,
                        (int(x), int(y)),
                        3,
                        (0, 0, 255),
                        -1
                    )

                    cv2.putText(
                        frame,
                        f"({x}, {y})",
                        (int(x) + 5, int(y) - 5),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (255, 0, 0),
                        1
                    )

            detected = len(detected_circles)

            # ======================================
            # VALIDACAO DA AQUISICAO
            # ======================================

            self.process_acquisition(detected_circles)

            # Exibe informacoes na imagem
            cv2.putText(
                frame,
                f"Circulos detectados: {detected}",
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2
            )

            with self.acquisition_lock:

                if self.expected_count is not None:

                    status = (
                        f"Aquisicao: {detected}/"
                        f"{self.expected_count}"
                    )

                    cv2.putText(
                        frame,
                        status,
                        (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.6,
                        (255, 255, 0),
                        2
                    )

            output_msg = self.bridge.cv2_to_imgmsg(
                frame,
                encoding='bgr8'
            )

            output_msg.header = msg.header

            self.image_pub.publish(output_msg)

        except CvBridgeError as error:

            rospy.logerr(
                "Erro CvBridge: %s",
                error
            )


if __name__ == '__main__':

    try:

        detector = HoughCircleDetector()

        rospy.spin()

    except rospy.ROSInterruptException:

        pass

