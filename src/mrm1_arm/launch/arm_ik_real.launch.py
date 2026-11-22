"""
Launch: IK + verifikasi FK pada lengan MRM1 ASLI (jalan di LAPTOP).

Prasyarat: dashboard laptop jalan (gateway :9091), layanan 'telemetry_receiver'
dan 'robot_visualization' aktif (memuat remote_joint_state_merger), dan lengan
di-ARM dari dashboard. Lift di-home otomatis sebelum eksekusi pertama.
Reposisi platform (target terlalu dekat/jauh) butuh teleop base "Aktifkan
kontrol" di dashboard; matikan dengan reposition:=false.

  export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp   # untuk ros2 topic pub
  ros2 launch mrm1_arm arm_ik_real.launch.py
  ros2 launch mrm1_arm arm_ik_real.launch.py execute:=none        # hitung saja
  ros2 topic pub --once /arm/ik_target geometry_msgs/msg/PointStamped \
    "{header: {frame_id: mast_link}, point: {x: 0.47, y: 0.0, z: 0.30}}"

Hasil Bab 4:
  /arm/fk_status         FK dari solusi IK (verifikasi model, Pers. 3.27-3.34)
  /arm/fk_status_actual  FK dari posisi sendi TERUKUR (galat eksekusi nyata)
  csv_model / csv_actual dicatat satu baris per target.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    execute = LaunchConfiguration('execute')
    csv_model = LaunchConfiguration('csv_model')
    csv_actual = LaunchConfiguration('csv_actual')
    reposition = LaunchConfiguration('reposition')
    p_min_work = LaunchConfiguration('p_min_work')
    p_max_work = LaunchConfiguration('p_max_work')
    p_ref_work = LaunchConfiguration('p_ref_work')
    return LaunchDescription([
        # Default = domain laptop lama (7 + Cyclone loopback), supaya node tidak
        # "tuli" bila terminal lupa export. Nilainya bisa ditimpa lewat
        # MRM1_ROS_DOMAIN_ID/MRM1_RMW_IMPLEMENTATION/MRM1_CYCLONEDDS_URI (mis. unit
        # systemd Jetson, domain 0) tanpa mengubah perilaku laptop yang sudah teruji.
        SetEnvironmentVariable('ROS_DOMAIN_ID',
                               EnvironmentVariable('MRM1_ROS_DOMAIN_ID', default_value='7')),
        SetEnvironmentVariable('RMW_IMPLEMENTATION',
                               EnvironmentVariable('MRM1_RMW_IMPLEMENTATION', default_value='rmw_cyclonedds_cpp')),
        SetEnvironmentVariable('CYCLONEDDS_URI',
                               EnvironmentVariable('MRM1_CYCLONEDDS_URI',
                                   default_value='file:///home/ais/mrm1_ws/config/cyclonedds_laptop.xml')),
        DeclareLaunchArgument('execute', default_value='gateway',
                              description="'gateway' (gerakkan lengan asli) atau 'none'"),
        DeclareLaunchArgument('reposition', default_value='true',
                              description='reposisi platform otomatis bila p di luar [p_min, p_max] '
                                          '(butuh teleop base diaktifkan di dashboard)'),
        DeclareLaunchArgument('p_min_work', default_value='0.30',
                              description='jangkauan kerja minimum (m, dari sumbu pan)'),
        DeclareLaunchArgument('p_max_work', default_value='0.38',
                              description='jangkauan kerja maksimum (m); p=0.36 lolos tanpa overload 2026-10-27'),
        DeclareLaunchArgument('p_ref_work', default_value='0.33',
                              description='jarak acuan reposisi (m)'),
        DeclareLaunchArgument('csv_model', default_value='~/mrm1_ws/hasil/arm_fk_model.csv'),
        DeclareLaunchArgument('csv_actual', default_value='~/mrm1_ws/hasil/arm_fk_actual.csv'),
        Node(package='mrm1_arm', executable='arm_ik_node', name='arm_ik_node', output='screen',
             parameters=[{'params_set': 'real', 'execute': execute,
                          'joint_states_topic': '/remote_joint_states',
                          'lift_steps_topic': '/remote/lift/steps',
                          # Jendela kerja (2026-10-28, lengan atas 17,5 cm, gripper tanpa servo):
                          # p >= 0.30 (shoulder maks -3 deg + aturan lift), p <= 0.38 (torsi), acuan 0.33.
                          'p_min_work': ParameterValue(p_min_work, value_type=float),
                          'p_max_work': ParameterValue(p_max_work, value_type=float),
                          'p_ref_work': ParameterValue(p_ref_work, value_type=float),
                          # Tahan target 5 s lalu ke pose istirahat (shoulder 2xXL430 lemah).
                          'hold_s': 5.0,
                          'reposition': ParameterValue(reposition, value_type=bool)}]),
        Node(package='mrm1_arm', executable='arm_fk_verifier', name='arm_fk_verifier',
             output='screen',
             parameters=[{'params_set': 'real', 'joint_topic': '/arm/ik_solution',
                          'csv_path': csv_model}]),
        Node(package='mrm1_arm', executable='arm_fk_verifier', name='arm_fk_verifier_actual',
             output='screen',
             parameters=[{'params_set': 'real', 'joint_topic': '/remote_joint_states',
                          'csv_path': csv_actual, 'pitch_tol_deg': 1.0,
                          'target_topic': '/arm/ik_target_executed'}],
             remappings=[('/arm/fk_status', '/arm/fk_status_actual'),
                         ('/arm/fk_position', '/arm/fk_position_actual')]),
    ])
