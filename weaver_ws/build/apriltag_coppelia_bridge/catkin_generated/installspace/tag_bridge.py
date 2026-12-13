
#!/usr/bin/env python3

import rospy
import math

from apriltag_ros.msg import AprilTagDetectionArray
from std_msgs.msg import String


def quaternion_to_rotation_matrix(q):

    x = q.x
    y = q.y
    z = q.z
    w = q.w

    # Normalizar quaternion
    norm = math.sqrt(x*x + y*y + z*z + w*w)

    if norm == 0:
        raise ValueError("Quaternion invalido")

    x /= norm
    y /= norm
    z /= norm
    w /= norm

    R = [
        [
            1 - 2*(y*y + z*z),
            2*(x*y - z*w),
            2*(x*z + y*w)
        ],
        [
            2*(x*y + z*w),
            1 - 2*(x*x + z*z),
            2*(y*z - x*w)
        ],
        [
            2*(x*z - y*w),
            2*(y*z + x*w),
            1 - 2*(x*x + y*y)
        ]
    ]

    return R


def main():

    rospy.init_node('tag_bridge')

    tag_id = rospy.get_param('~tag_id', 0)

    input_topic = rospy.get_param(
        '~input_topic',
        '/tag_detections'
    )

    output_topic = rospy.get_param(
        '~output_topic',
        '/tag_pose_string'
    )

    publisher = rospy.Publisher(
        output_topic,
        String,
        queue_size=10
    )

    def detection_callback(msg):

        for detection in msg.detections:

            if tag_id not in detection.id:
                continue

            pose = detection.pose.pose.pose

            # Posição
            tx = pose.position.x
            ty = pose.position.y
            tz = pose.position.z

            # Orientação
            R = quaternion_to_rotation_matrix(
                pose.orientation
            )

            # Matriz homogênea
            T = [
                [R[0][0], R[0][1], R[0][2], tx],
                [R[1][0], R[1][1], R[1][2], ty],
                [R[2][0], R[2][1], R[2][2], tz],
                [0.0,     0.0,     0.0,     1.0]
            ]

            # Formatação da matriz
            output = "ID: {}\n".format(tag_id)
            output += "T_camera_tag:\n"

            for row in T:
                output += "[ " + "  ".join(
                    "{: .6f}".format(value)
                    for value in row
                ) + " ]\n"

            publisher.publish(
                String(data=output)
            )

            rospy.loginfo(
                "Matriz homogenea da AprilTag publicada."
            )

    rospy.Subscriber(
        input_topic,
        AprilTagDetectionArray,
        detection_callback,
        queue_size=1
    )

    rospy.loginfo("Ponte AprilTag-Coppelia iniciada.")
    rospy.loginfo("Aguardando AprilTag ID: {}".format(tag_id))

    rospy.spin()


if __name__ == '__main__':
    main()

