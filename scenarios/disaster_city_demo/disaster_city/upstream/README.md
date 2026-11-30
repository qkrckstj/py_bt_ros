# 무작위 도시 지도와 ROS 2 작업 진행 표시기
city.wbt는 건물 12채와 도로 공간을 가진 정적 Webots R2025a 월드다. city.yaml과 city.pgm은 동일 기하에서 생성한 Nav2용 점유 지도다. scenario.json은 시뮬레이터용 배치 정답이며 정책에 그대로 노출하지 않는다. 좌표는 미터, ENU다. 기본 시드는 1128이다. 다른 배치는 Pillow 설치 후 python3 generate.py 42로 생성한다.

기존 LIMO launch에서 city.wbt에 시뮬레이션용 LIMO 6대를 scenario.json의 starts에 생성하고 map_server에 city.yaml을 지정하는 연결이 필요하다. 장애물·통로 지도와 임무 위치는 별개다. 작업별 work_positions는 각 로봇의 개별 목표다. 그림자·무선 거리 제약은 이 지도에 포함하지 않았다.

hud.py는 ROS 2(rclpy, std_msgs)와 Tk가 있는 머신에서 python3 hud.py로 실행한다. /disaster/observation에 std_msgs/String으로 공개 관측 JSON을 보내는 임무 관리자가 필요하다. tasks에 발견한 작업만 보낸다. 메시지 예시:

    {"time_s":60,"tasks":{"3":{"kind":"fire","minimum":2,"working":3,"seconds":30,"progress_s":15,"state":"working"}}}

진행 막대는 위 예시에서 50%다. state는 pending, working, paused, done 중 하나다. 임무 시계와 진행량은 임무 관리자에서 계산한다. 이 패키지는 지도와 표시기를 제공하며 로봇 주행·임무 관리 launch는 별도다.
