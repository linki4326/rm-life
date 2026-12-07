想要调好自瞄 首先得知道他自瞄具体是如何实现的 也才能知道总体的优化思路 所以先
主要解析一下mpc的预测流程及轨迹规划规划操作
```cpp
auto plan = planner.plan(target, gs.bullet_speed);
```
从standard.cpp出来 轨迹规划主要就是这行代码/
点进来看一下/
```cpp
Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) return {false};

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);//嵌套一次plan 使用的是另一个重载
}
```
这里是第一次进行ekf预测的地方 和aimmer一样 两个延迟时间对应高转速和低转速/
这部分和aimmer里面一样 高转速对应一个延迟 低转速对应一个延迟/
最终得到的是从相机取到画面的时间预测到未来我们想要预测的时间/
接着往下看 嵌套了一个plan重载 这里是开始轨迹规划
```cpp
Eigen::Vector3d xyz;
  auto min_dist = 1e10;
  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();//.norm=sqrt(x^2+y^2) 计算向量的模
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
    }
  }
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  target.predict(bullet_traj.fly_time);//第一次预测 目的是得到一个大概的飞行时间
```
这里是选择最前面的那一块装甲板 初步预测弹丸飞过去所需要的时间 并把预测目标也推到这一时刻 接下来就是获取轨迹了
```cpp
 double yaw0;
  Trajectory traj;
  try {
    yaw0 = aim(target, bullet_speed)(0);
    traj = get_trajectory(target, yaw0, bullet_speed);//traj是一个4行100列的矩阵 记录了yaw pitch的轨迹
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }
```
这一步就主要进行两个操作 
# yaw0 = aim(target, bullet_speed)(0);
```cpp
Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  Eigen::Vector3d xyz;
  double yaw;
  auto min_dist = 1e10;

  for (auto & xyza : target.armor_xyza_list()) {
    auto dist = xyza.head<2>().norm();
    if (dist < min_dist) {
      min_dist = dist;
      xyz = xyza.head<3>();
      yaw = xyza[3];
    }
  }
  debug_xyza = Eigen::Vector4d(xyz.x(), xyz.y(), xyz.z(), yaw);

  auto azim = std::atan2(xyz.y(), xyz.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj.pitch - pitch_offset_};
}
```
他再次遍历了一次装甲板 并选择最前面的那块(why) 这里我的理解是如果预测后最前面的装甲板从第一块变成第二块就要更换目标 对应的到后面tinympc做提前减速(补) 然后返回它的yaw和pitch(补偿过的) 这里主要是为了下一步获取轨迹做准备 
# traj = get_trajectory(target, yaw0, bullet_speed);
```cpp
Trajectory Planner::get_trajectory(Target & target, double yaw0, double bullet_speed)
{
  Trajectory traj;

  target.predict(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = aim(target, bullet_speed);//前50ms的yaw pitch 预测值

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto yaw_pitch = aim(target, bullet_speed);

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto yaw_pitch_next = aim(target, bullet_speed);

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  return traj;
}
```
这里就是写了个for循环 然后将装甲板的状态往回推50ms 然后将他的轨迹和速度塞进traj里 得到一个4*100的矩阵 方便做后续的轨迹规划(限位)
```cpp
 Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);//将traj的第一列赋值给x0
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);
```
这里就是将刚刚得到的轨迹塞进mpc中进行限位(轨迹) 然后就是设置发送的yaw和pitch
```cpp
Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);//yaw约束后再加上yaw0
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);
  ```
  这其中```plan.target_yaw```是未经限位的yaw(或者说 理想情况下gimbal_yawj应该到达的位置) 而真正发送的是```plan.yaw```这是为了妥协云台性能而做了限制后的yaw 这两轨迹注定不会重合 所以 就引出了火控 
  ```cpp
auto shoot_offset_ = 2;
  plan.fire =
    std::hypot(//求平方和的平方根
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;
  return plan;
}
```
我们看yaw的即可这里是将未经限制的轨迹与经过限制后的轨迹相减 得到解算轨迹和理想轨迹的距离 然后这个距离小于一定差值 就同意发射 其中 shoot_offset按照TJmd的说法 是为了抵消从发射消息发出到弹丸接触摩擦轮之间的延迟/
就从代码整体来看 因为并没有关于云台状态更新的地方 整套代码都是建立在预测的地方 因此这对云台跟随延迟提出很高的要求(或者说云台此时的状态应该和mpc规划的状态同步) 但是实际的操作中 云台响应通常是有延迟的 所以在调试的时候 我们需要实际目标的曲线来判断目标轨迹(即此时此刻云台所要对准目标的位置)和实际轨迹之间的距离 为什么需要个曲线呢/
根据TJmd中关于轨迹视角下自瞄理论的 ```如果云台轨迹和射击轨迹重合，则任意时刻从枪管射出的子弹均会命中装甲板``` 引入mpc的目的不止是因为常规的aimmer会导致超调 这更是另一种瞄准逻辑(用mpc进行轨迹规划得到加速度用于前馈 使得云台响应延迟大幅降低的同时 提高重合射击轨迹段的比例 且在此段内的开火都能命中) 我觉得这才是TJ使用mpc的原因 证据就在TJ的火控和debug代码中 前者(火控)允许发射的条件就是预测的(带发射延迟)未做约束的轨迹与约束后的轨迹的差距只要小于某个差值(fire_thresh)就允许发射 ```开火延迟问题和提前开火决策。从开火命令发送到子弹出膛（摩擦轮掉速）存在时间延迟t_fire，仅考虑当前位置误差进行开火判断并不严谨。轨迹规划器会生成一段时间内的轨迹序列，通过查询t_fire时刻射击轨迹和对应规划后轨迹的误差，判断经过t_fire时间后子弹是否应该出膛，从而实现更加精细的开火决策。``` 后者(auto_aim_debug代码)中 并没有设置当前目标的轨迹 因为默认plan_yaw和gimbal_yaw的轨迹是重合的(差距很小) TJ调试的视频中也印证了这一点 gimbal_yaw和target_yaw(没有被约束过的预测的yaw)几乎重合的/
而我们目前很难做到这点 因此mpc也显得十分难调 /
我试着去找解决方法/
一个是更换火控 队里也仿造shooter写了一个火控 但是不知道效果怎么样 
还有一个是降低响应延迟 在上科的文档里是这样写的 ```前馈提供了 80-90% 的驱动力（因为物理模型覆盖了主要的动力学效应），PID 只负责修正剩下 10-20% 的误差。对比纯 PID 反馈——需要先产生误差才能纠正——前馈 + 反馈架构的跟踪延迟和超调量都大幅降低。这种"位置-速度-加速度/电流"三级控制中，电流是最内层——它直接正比于扭矩，是云台最底层的物理控制量。PID 输出的 I_fb 直接叠加在前馈电流上，控制回路因此只有一层（电流/扭矩层），避免了外环 PID→内环 PID 的级联延迟。``` 和ocean交流后 我们队里的mpc依旧是双环pid最后输出再叠加云台动力学模型 听说之前尝试没有采用是因为稳定性较差/