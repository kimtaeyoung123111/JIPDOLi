#!/usr/bin/env bash
# 젯슨 본체(JetPack)에서 ROS 2 Jazzy 컨테이너를 처음 만들 때 한 번 실행한다.
#   --network host : 노트북(Nav2)과 같은 네트워크에서 DDS로 서로 찾기 위해 필요
#   --privileged, /dev 공유 : 모터 보드(USB), 라이다(USB), UM7(ttyTHS1)에 접근
#   ~/ros2_ws 공유 : 워크스페이스를 젯슨 본체에 두어 컨테이너를 지워도 코드가 남음
#
# 다음부터는 새로 만들지 않고 다시 들어간다:
#   docker start -ai amr        (멈춰 있을 때)
#   docker exec -it amr bash    (이미 켜져 있을 때, 터미널 추가)

docker run -it --name amr \
  --network host \
  --privileged \
  -v /dev:/dev \
  -v "$HOME/ros2_ws:/root/ros2_ws" \
  ros:jazzy-ros-base bash
