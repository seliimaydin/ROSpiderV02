import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist


class HexapodAutonomousWalker(Node):

    def __init__(self):
        super().__init__('autonomous_walker')

        self.publisher_ = self.create_publisher(
            JointTrajectory,
            '/hexapod_joint_group_controller/joint_trajectory',
            10
        )
        # Sıra phantomx_control.yaml ile aynı: RF, LF, RM, LM, RR, LR; her bacakta coxa, femur, tibia
        self.joint_names = [f'{j}_joint_{leg}' for leg in ['RF', 'LF', 'RM', 'LM', 'RR', 'LR']
                            for j in ['coxa', 'femur', 'tibia']]

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # Zamanlayıcı (0.1 saniye)
        self.timer = self.create_timer(0.1, self.walk_cycle)

        self.phase = 0
        self.linear_x = 0.0
        self.angular_z = 0.0

    def cmd_vel_callback(self, msg):
        self.linear_x = msg.linear.x
        self.angular_z = msg.angular.z

    def walk_cycle(self):
        # Hareket yoksa dur
        if abs(self.linear_x) < 0.01 and abs(self.angular_z) < 0.01:
            return

        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        fwd_val = 0.5  # Dönüş ve ileri gitme miktarı

        # --- DÜZELTİLMİŞ DÖNÜŞ VE İLERİ MANTIĞI ---
        if abs(self.angular_z) > 0.1:
            # Sola dönüş (Pozitif z): Sağlar ileri (+), Sollar geri (-)
            # Sağa dönüş (Negatif z): Sağlar geri (-), Sollar ileri (+)
            fwd_R = fwd_val if self.angular_z > 0 else -fwd_val
            fwd_L = -fwd_val if self.angular_z > 0 else fwd_val
        else:
            # Normal İleri/Geri
            fwd_R = fwd_val if self.linear_x > 0 else -fwd_val
            fwd_L = fwd_val if self.linear_x > 0 else -fwd_val

        # Bacak açıları [coxa, femur, tibia]; femur + = aşağı, tibia 0 = düz.
        # Basış: gövde altı yerden 45 mm, ayak coxa ekseninin 65 mm dışında (femur 19° yukarı).
        # Kaldırma: femur 0.35 rad daha yukarı, ayak ~13 mm kalkar.
        lift_R = [fwd_R, -0.68, 2.018]
        push_R = [-fwd_R, -0.33, 2.018]
        lift_L = [-fwd_L, -0.68, 2.018]
        push_L = [fwd_L, -0.33, 2.018]

        # Tripod Gait Fazları
        if self.phase == 0:
            positions = lift_R + push_L + push_R + lift_L + lift_R + push_L
            self.phase = 1
        else:
            positions = push_R + lift_L + lift_R + push_L + push_R + lift_L
            self.phase = 0

        # Servolar hedefe bir yürüyüş adımı (0.1 s) içinde ulaşacak şekilde
        msg.points = [JointTrajectoryPoint(positions=positions, time_from_start=Duration(nanosec=100_000_000))]

        self.publisher_.publish(msg)


def main():
    rclpy.init()
    node = HexapodAutonomousWalker()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
