cmake_minimum_required(VERSION 3.0.2)
project(ib2_msgs)

# 元は jaxa/int-ball2_platform_works の noetic ブランチ（b24d134）。Apache License 2.0。
# 変更: このプログラムが使う型だけを残して、このファイルを書き直した（残した型の定義は変えていない）。
find_package(catkin REQUIRED COMPONENTS actionlib_msgs geometry_msgs std_msgs message_generation)
add_message_files(FILES CtlStatusType.msg Navigation.msg NavigationStatus.msg)
add_action_files(FILES CtlCommand.action NavigationStartUp.action)
generate_messages(DEPENDENCIES actionlib_msgs geometry_msgs std_msgs)
catkin_package(CATKIN_DEPENDS actionlib_msgs geometry_msgs std_msgs message_runtime)
