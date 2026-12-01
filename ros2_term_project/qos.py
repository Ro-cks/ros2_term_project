from rclpy.qos import QoSProfile

try:  # Galactic 이후
    from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
except ImportError:  # Foxy
    from rclpy.qos import QoSDurabilityPolicy as DurabilityPolicy
    from rclpy.qos import QoSReliabilityPolicy as ReliabilityPolicy

# start_car 토픽용 QoS (ROS 1의 latched 토픽과 같은 역할)
# starter가 한 번 발행한 차량 이름을 늦게 뜬 노드도 받을 수 있도록
# TRANSIENT_LOCAL로 마지막 메시지를 보관한다.
# 구독 측도 반드시 같은 QoS를 써야 보관된 메시지를 받는다.
START_CAR_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
