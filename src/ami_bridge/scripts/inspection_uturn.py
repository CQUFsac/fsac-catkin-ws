#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""inspection_uturn.py — Vehicle inspection: straight 10m, U-turn, straight back.

车检（task_id 5）的另一支备选：要哪支就把哪支改名成 inspection.py 覆盖过去，
task_manager._insp() 按名字调用，不用改它。

开环定时，无位置反馈。掉头是 Ackermann 弧线，不是原地转 —— 车头反转后
继续用 +v 就是往回开。终点停在起点侧方 2R 处，不是回到原点。
"""
import math
import rospy
from geometry_msgs.msg import Twist

if __name__ == "__main__":
    # 节点名与 inspection.py 保持一致：这个文件将来会被改名成 inspection.py
    rospy.init_node("inspection")

    speed    = rospy.get_param("~speed", 0.3)         # m/s
    distance = rospy.get_param("~distance", 10.0)     # m, 直行段长度
    turn_r   = rospy.get_param("~turn_radius", 3.0)   # m, 掉头弧半径
    turn_dir = rospy.get_param("~turn_dir", 1)        # +1 左掉头 / -1 右掉头
    rate     = rospy.get_param("~rate", 25.0)         # Hz
    override = rospy.get_param("~duration", 0.0)      # >0 覆盖总时长(干跑用)

    # 显式挡掉：除零会让本进程带 traceback 退出，而 task_manager._mon 只看
    # 「进程退出 + _procs 空」就报 auto-complete —— 任务会显示成正常跑完。
    if speed <= 0.0:
        rospy.logerr("[insp] speed must be > 0 (got %.3f)", speed)
        raise SystemExit(1)

    # vcu_bridge 把 /cmd_vel 的差速转成 Ackermann 转向角并钳在 +-max_steer，
    # 所以车能走出的最小半径是 R_min = wheelbase / tan(max_steer)。
    # 半径给得比 R_min 小不会转得更紧，只会被钳住 -> 掉头不足 180 度。
    wb     = rospy.get_param("/vcu_bridge/wheelbase", 1.55)
    msteer = rospy.get_param("/vcu_bridge/max_steer_angle", 30.0)
    r_min  = wb / math.tan(math.radians(msteer))
    if turn_r < r_min:
        rospy.logwarn("[insp] turn_radius %.2fm < R_min %.2fm -> 会被钳到 %.0f 度，"
                      "掉头转不满 180 度", turn_r, r_min, msteer)

    omega      = speed / turn_r                  # rad/s
    t_straight = distance / speed                # s
    t_turn     = math.pi * turn_r / speed        # s，180 度弧长 = pi*R
    total      = 2.0 * t_straight + t_turn
    run_for    = override if override > 0.0 else total

    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    r   = rospy.Rate(rate)
    t0  = rospy.Time.now()

    tw = Twist()
    rospy.loginfo("[insp] start: v=%.2f dist=%.1fm R=%.2fm dir=%+d | "
                  "去程 %.1fs, 掉头 %.1fs(w=%.3f), 回程 %.1fs, 总 %.1fs",
                  speed, distance, turn_r, turn_dir,
                  t_straight, t_turn, omega, t_straight, run_for)

    while not rospy.is_shutdown():
        elapsed = (rospy.Time.now() - t0).to_sec()
        if elapsed >= run_for:
            break
        if elapsed < t_straight:
            tw.linear.x, tw.angular.z = speed, 0.0
        elif elapsed < t_straight + t_turn:
            tw.linear.x, tw.angular.z = speed, turn_dir * omega
        else:
            # 车头已反转，同样的 +v 就是往回开
            tw.linear.x, tw.angular.z = speed, 0.0
        pub.publish(tw)
        r.sleep()

    # 发零并压住 ~0.3s：vcu_bridge 会缓存上一条 +v 继续发 50Hz，
    # 不压的话车会冲过终点，等门控 0.5s 断流才停。
    tw.linear.x = 0.0
    tw.angular.z = 0.0
    for _ in range(int(rate * 0.3)):
        if rospy.is_shutdown():
            break
        pub.publish(tw)
        r.sleep()
    rospy.loginfo("[insp] done")
