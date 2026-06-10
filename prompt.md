# V2.2-90分仿真交付版任务书：机场局部巡检机器人证据质量评价与主动补采系统

你现在是我的 ROS2 + Gazebo + Nav2 + 机器人视觉巡检系统开发助手。
本项目使用 Waveshare UGV Rover Jetson Orin ROS2 仿真小车作为实验平台，目标是完成一个可以支撑小论文投稿的机场局部巡检仿真系统。

请注意：现在不是简单 demo 阶段，也不是只要跑通一次就可以。
现在进入 **V2.2-90分仿真交付版**。

你的目标是交付一份接近“小论文主实验完成度”的仿真结果。
最终结果应该达到：

```text
仿真系统可运行
实验可复现
数据可统计
图表可入论文
结论可支撑
代码可迁移真机
```

如果某一项做不到，你必须明确指出缺口，不允许假装完成。

---

# 0. 总体原则

本项目核心贡献不是目标检测器本身，也不是普通导航，而是：

```text
证据质量评价 + 主动补采决策
```

系统要证明：

```text
机器人不是简单走完路线；
机器人要判断巡检证据是否合格；
证据不足时要主动生成补采动作；
补采后要显著提高有效证据覆盖率和图像证据质量。
```

最终论文核心表达应是：

```text
从“路径完成”转向“证据合格”；
从“开环巡检”转向“闭环补采”。
```

---

# 1. 当前基础

我们已有 V1 和 V2.1 基础。

## 1.1 V1 状态

V1 是 oracle / 调试版。

```text
pose = Gazebo 真值
bbox = 3D 目标尺寸 + 相机内外参投影
```

V1 已经跑通完整 18 项检查，并得到 18/18 全通过结果。

但 V1 不能作为论文主实验，因为它使用真值 pose 和投影 bbox，不是真实图像检测。

---

## 1.2 V2.1 状态

V2.1 已经要求：

```text
bbox 来自图像检测
至少 3 类语义锚点
完整 18 项检查
4 个场景
4 种方法对比
至少 80 次实验
自动生成 CSV、JSON、Markdown 报告和论文图
保存补采前后典型对比图
证明 Ours 的 ECR 最高
```

V2.1 的基本任务是正确的，但还不够“90分”。
现在 V2.2 要进一步补齐：

```text
1. 文献图表审查
2. 统计显著性分析
3. 消融实验
4. 阈值敏感性实验
5. 检测误差与 pose 误差分析
6. 更完整失败案例库
7. 真机迁移准备
8. 论文素材自动归档
```

---

# 2. V2.2 最终验收目标

V2.2 完成后，必须达到以下水平。

## 2.1 功能闭环

必须完整实现：

```text
UGV Rover Gazebo 仿真启动
机场局部场景加载
Nav2 导航
图像检测 bbox
语义锚点生成
局部巡检坐标系建立
初始巡检点生成
自动导航到巡检点
自动采图
证据质量评分
低质量证据识别
主动补采点生成
补采导航
补采图像评分
证据报告输出
实验数据统计
论文图表生成
```

---

## 2.2 实验闭环

必须完成：

```text
4 个场景
4 种方法
至少 5 次重复
总计至少 80 次实验
```

即：

```text
4 scenes × 4 methods × 5 runs = 80 runs
```

如果时间允许，升级为：

```text
4 scenes × 4 methods × 10 runs = 160 runs
```

---

## 2.3 论文闭环

必须能支撑这些结论：

```text
1. Ours 的有效证据覆盖率高于 Fixed、Fixed+Quality、Random Reacq。
2. Ours 能识别遮挡、尺度不足、曝光异常、角度不好等低质量证据。
3. 主动补采后，低质量检查项的 Q 分数显著提升。
4. 相比随机补采，Ours 使用更少或相近补采次数获得更高质量。
5. 系统能输出每个检查项的量化证据报告，而不是只判断机器人是否走完路线。
```

如果实验不能支持这些结论，不能宣布 V2.2 完成。

---

# 3. 文献图表审查要求

在开始最终实验之前，你必须做一个“文献图表审查”模块。

## 3.1 目标

如果你不确定论文应该出哪些图表和数据，你必须主动检索类似方向论文，包括：

```text
robotic inspection
visual inspection robot
active perception
next-best-view
inspection view planning
evidence quality
image quality assessment
autonomous inspection
airport runway inspection
mobile robot inspection
```

重点观察这些论文里常见的：

```text
系统流程图
机器人平台图
仿真/真实场景图
检测结果图
路径/轨迹图
视角选择图
覆盖率图
质量评分图
方法对比表
消融实验表
失败案例图
时间/距离/代价统计图
```

## 3.2 文献审查输出

请生成：

```text
experiment_data/literature_audit/
├── literature_table.csv
├── recommended_figures.md
├── recommended_metrics.md
└── paper_style_checklist.md
```

`literature_table.csv` 字段：

```text
paper_title
year
venue_or_source
task
robot_platform
main_method
main_metrics
figures_used
tables_used
what_we_should_copy
notes
```

## 3.3 文献审查最低要求

至少参考：

```text
3 篇 active perception / next-best-view 相关工作
2 篇 robotic inspection 相关工作
1 篇机场/跑道/航空巡检相关工作
```

不要只复制标题，要总结它们的图表风格。

## 3.4 输出结论

你必须回答：

```text
这些论文通常怎么证明方法有效？
它们画了什么图？
它们统计了什么指标？
我们的论文应该对应生成哪些图？
哪些图是必须有的？
哪些图是加分项？
```

---

# 4. 检测模式设计

系统必须支持以下检测模式。

## 4.1 mode=v1_truth_projection

仅调试使用，不作为论文主结果。

```text
pose = Gazebo 真值
bbox = 3D 目标尺寸投影
```

用途：

```text
验证闭环是否能跑
快速定位 bug
```

严禁：

```text
把 V1 结果当成论文主实验
```

---

## 4.2 mode=v2_color_detection

V2.2 基础主实验模式。

```text
bbox = 图像颜色 / 标记检测结果
pose = Gazebo 真值或预设 pose
```

必须保存：

```text
raw image
debug bbox image
bbox 坐标
confidence
检测失败记录
```

这个模式可以用于主实验，但论文里必须如实说明：

```text
bbox 来自图像检测；
pose 在本阶段可由仿真环境辅助提供；
系统重点验证证据质量评价与主动补采闭环。
```

---

## 4.3 mode=v2_depth_pose_detection

V2.2 加分模式，强烈建议完成。

```text
bbox = 图像检测结果
depth = 深度图
camera_info = 相机内参
TF = 相机到 map 变换
pose = bbox 中心区域 depth 反投影得到的目标估计位置
```

目标：

```text
减少对 Gazebo 真值 pose 的依赖
提高“语义锚点导航”的说服力
```

## 4.4 depth pose 计算

输入：

```text
bbox center: u, v
depth: z
camera intrinsics: fx, fy, cx, cy
```

相机坐标：

```text
X = (u - cx) * z / fx
Y = (v - cy) * z / fy
Z = z
```

再通过 TF 转到 map 坐标。

## 4.5 depth pose 误差评估

必须记录：

```text
estimated_x
estimated_y
estimated_z
truth_x
truth_y
truth_z
pose_error
```

保存到：

```text
metrics/detection_result.csv
```

验收标准：

```text
平均 pose_error < 0.30 m 为合格
平均 pose_error < 0.20 m 为优秀
```

如果达不到，也要记录失败原因。

---

# 5. 场景设计要求

必须实现 4 个主场景 + 2 个加分场景。

## 5.1 主场景 S1：apron_basic.world

正常场景。

```text
目标清楚
无遮挡
光照正常
导航通畅
```

用途：

```text
验证系统基础闭环
```

预期：

```text
Fixed 也能有较高 ECR
Ours 补采次数少
```

---

## 5.2 主场景 S2：apron_occlusion.world

遮挡场景。

必须包含：

```text
轮挡被部分遮挡
轮胎局部被遮挡
起落架部分被遮挡
```

目标：

```text
验证 visibility / completeness 下降
验证系统能换角度补采
```

必须保存论文图：

```text
补采前：遮挡，Q 低
补采后：换角度，Q 提升
```

---

## 5.3 主场景 S3：apron_lighting.world

光照异常场景。

必须包含：

```text
局部过曝
局部欠曝
反光
阴影
```

目标：

```text
验证 exposure_score
验证曝光异常触发补采或重拍
```

必须保存论文图：

```text
补采前：过曝 / 欠曝
补采后：换角度或重拍后改善
```

---

## 5.4 主场景 S4：apron_scale_angle.world

尺度与角度异常场景。

必须包含：

```text
初始巡检点距离过远
目标 bbox 太小
目标部分出画面
观察角度偏差大
```

目标：

```text
验证 scale_score
验证 angle_score
验证 completeness_score
```

必须保存论文图：

```text
补采前：目标太小 / 角度差
补采后：目标尺度合适 / 角度改善
```

---

## 5.5 加分场景 S5：apron_mixed_challenge.world

综合困难场景。

包含：

```text
遮挡 + 光照 + 角度 + 目标尺度异常
```

用途：

```text
展示系统在复杂情况下仍可工作
```

这个场景不要求所有方法都表现好，但必须保存失败案例。

---

## 5.6 加分场景 S6：apron_shifted_layout.world

目标位置变化场景。

将轮胎、轮挡、起落架、地面线整体移动或旋转。

用途：

```text
证明语义锚点生成巡检点优于固定地图点
```

必须比较：

```text
Fixed vs Ours
```

预期：

```text
Fixed 因目标位置变化而拍不好
Ours 能根据锚点重新生成巡检点
```

---

# 6. 方法对比要求

必须实现 4 个主方法 + 3 个消融方法。

## 6.1 主方法 M1：Fixed

固定点巡检。

```text
人工预设固定巡检点
按点导航拍照
不做质量评价
不补采
```

离线仍需计算证据质量，用于对比。

保存：

```text
experiment_result.csv
evidence_detail.csv
inspection_report.md
```

---

## 6.2 主方法 M2：Fixed + Quality

固定点 + 质量评价。

```text
按固定点拍照
评价证据质量
发现低质量只记录，不补采
```

用途：

```text
证明“知道失败”还不够
```

---

## 6.3 主方法 M3：Random Reacquisition

随机补采。

```text
发现低质量后，在目标周围随机选择补采点
```

要求：

```text
随机种子可控
每次补采点记录
不能暗中用 Ours 的评分策略
```

用途：

```text
证明不是多拍就够，而是要质量驱动选择视角
```

---

## 6.4 主方法 M4：Ours

证据质量驱动主动补采。

流程：

```text
识别低质量检查项
判断失败原因
生成候选补采点
估计证据收益
过滤不可达点
选择最优补采点
导航补采
重新评分
```

目标函数：

```text
v* = argmax_v [
    alpha * ExpectedEvidenceGain(v)
  - beta  * MotionCost(v)
  - gamma * CollisionRisk(v)
  - delta * ViewInvalidPenalty(v)
]
```

默认权重：

```text
alpha = 1.0
beta = 0.2
gamma = 1.0
delta = 1.0
```

---

# 7. 消融实验方法

必须实现至少 3 个消融，最好 4 个。

## 7.1 Ablation A：Ours without semantic anchors

```text
不用语义锚点生成点
使用固定地图点或固定模板点
```

验证：

```text
目标位置变化时，固定点失效
```

指标：

```text
目标进入视野比例
有效证据覆盖率
平均质量分
```

---

## 7.2 Ablation B：Ours without quality scoring

```text
只拍照
不做证据质量评分
不触发补采
```

验证：

```text
没有质量评价，系统不知道哪些证据不合格
```

---

## 7.3 Ablation C：Ours without active reacquisition

```text
做质量评分
但不执行补采
```

验证：

```text
仅评分不能提高最终证据覆盖率
```

---

## 7.4 Ablation D：Ours with simple close-only reacquisition

```text
所有失败都只靠近重拍
不根据失败原因换角度
```

验证：

```text
质量驱动补采优于单一靠近规则
```

---

# 8. 检查项设计

必须保留完整 18 项检查。

建议结构：

```text
tire:
  tire_visible
  tire_full_view
  tire_scale_ok
  tire_clear

wheel_chock:
  chock_visible
  chock_position_visible
  chock_not_occluded
  chock_clear

landing_gear:
  gear_visible
  gear_structure_visible
  gear_clear
  gear_angle_ok

ground_line:
  line_visible
  line_continuity
  line_clear
  line_position_relative

global:
  scene_coverage_ok
  report_image_complete
```

总计约 18 项。

每项必须输出：

```text
q_total
passed
failure_reason
image_path
debug_image_path
is_reacquisition
before_or_after
```

---

# 9. 证据质量评分模型

必须实现可解释评分。

## 9.1 总分

```text
Q = w_v * visibility
  + w_s * scale_score
  + w_c * completeness
  + w_b * sharpness_score
  + w_e * exposure_score
  + w_a * angle_score
```

默认：

```text
w_v = 0.25
w_s = 0.20
w_c = 0.20
w_b = 0.15
w_e = 0.10
w_a = 0.10
```

要求：

```text
所有权重之和 = 1.0
每个子分数范围 0~1
Q 范围 0~1
```

## 9.2 合格阈值

默认：

```text
Q >= 0.75：合格
0.50 <= Q < 0.75：可疑，需要补采
Q < 0.50：不合格，必须补采
```

---

## 9.3 子分数要求

### visibility

来自检测置信度和是否检测到目标。

```text
未检测到目标：0
检测到目标：confidence
```

### scale_score

根据 bbox 面积占图像比例。

```text
太小：低分
适中：高分
太大：低分
```

### completeness

根据 bbox 是否贴边、是否被截断。

```text
完整在画面内：高分
接近边界或出画面：低分
```

### sharpness_score

使用拉普拉斯方差。

```text
sharpness = Var(Laplacian(gray))
```

### exposure_score

使用亮度均值、过曝比例、欠曝比例。

```text
over_exposed_ratio = gray > 245
under_exposed_ratio = gray < 10
```

### angle_score

根据相机朝向目标的角度误差估计。

```text
angle_error < 15°：高分
15°~45°：中等
>45°：低分
```

---

# 10. 阈值敏感性实验

这是 V2.2 新增项，必须做。

## 10.1 目标

证明结果不是靠某个阈值“调出来”的。

## 10.2 阈值组

至少测试：

```text
Q_threshold = 0.65
Q_threshold = 0.70
Q_threshold = 0.75
Q_threshold = 0.80
```

## 10.3 记录指标

```text
ECR
Mean_Q
Num_Reacquisition
RecoveryRate
Inspection_Time
```

## 10.4 输出图

保存：

```text
experiment_data/all_results/threshold_sensitivity.png
```

图中展示：

```text
不同阈值下 Ours 与 baseline 的 ECR
不同阈值下补采次数变化
```

验收：

```text
Ours 在多个阈值下仍优于 baseline
```

---

# 11. 统计显著性分析

V2.2 必须做统计汇总。

## 11.1 输入

```text
all_results.csv
```

## 11.2 对每个方法统计

```text
mean
std
median
min
max
95% confidence interval
```

指标包括：

```text
ECR
Mean_Q
Num_Reacquisition
Inspection_Time
Travel_Distance
RecoveryRate
```

## 11.3 显著性检验

如果环境中有 scipy，执行：

```text
t-test 或 Mann-Whitney U test
```

比较：

```text
Ours vs Fixed
Ours vs Fixed+Quality
Ours vs Random Reacq
```

保存：

```text
experiment_data/all_results/statistical_tests.csv
```

字段：

```text
metric
method_a
method_b
test_name
p_value
significant
```

如果没有 scipy，也必须至少输出均值、标准差和置信区间。

---

# 12. 实验运行计划

## 12.1 最低实验计划

```text
4 scenes × 4 methods × 5 seeds = 80 runs
```

场景：

```text
apron_basic
apron_occlusion
apron_lighting
apron_scale_angle
```

方法：

```text
fixed
fixed_quality
random_reacq
ours
```

随机种子：

```text
0, 1, 2, 3, 4
```

---

## 12.2 加分实验计划

```text
6 scenes × 4 methods × 5 seeds = 120 runs
```

增加：

```text
apron_mixed_challenge
apron_shifted_layout
```

---

## 12.3 更强实验计划

```text
4 scenes × 4 methods × 10 seeds = 160 runs
```

如果时间充足，优先跑 160 次。

---

# 13. 每次实验必须保存的数据

所有数据统一保存到 workspace 根目录：

```text
airport_inspection_ws/experiment_data/
```

每个 run 目录：

```text
experiment_data/<run_id>/
├── images/
│   ├── raw/
│   ├── debug_bbox/
│   ├── before_reacquisition/
│   ├── after_reacquisition/
│   └── failure_cases/
├── metrics/
│   ├── experiment_result.csv
│   ├── evidence_detail.csv
│   ├── nav_result.csv
│   ├── reacquisition_result.csv
│   ├── detection_result.csv
│   ├── viewpoint_candidates.csv
│   ├── quality_breakdown.csv
│   └── system_status.csv
├── reports/
│   ├── inspection_report.json
│   ├── inspection_report.csv
│   └── inspection_report.md
├── figures/
│   ├── trajectory.png
│   ├── inspection_points.png
│   ├── evidence_score_bar.png
│   ├── before_after_reacquisition.png
│   ├── failure_case.png
│   └── scene_overview.png
├── config_snapshot/
├── rosbag/
└── README.md
```

---

# 14. CSV 字段要求

## 14.1 experiment_result.csv

```text
run_id
scene_name
method_name
detector_mode
pose_mode
start_time
end_time
total_time
world_file
map_file
random_seed
total_inspection_items
passed_items_before_reacquisition
passed_items_after_reacquisition
evidence_coverage_before
evidence_coverage_after
mean_quality_before
mean_quality_after
num_reacquisition
reacquisition_success_rate
recovery_rate
navigation_success_rate
travel_distance
inspection_time
report_complete
```

---

## 14.2 evidence_detail.csv

```text
run_id
scene_name
method_name
detector_mode
pose_mode
object_id
object_class
inspection_item
goal_id
image_path
debug_image_path
is_reacquisition
q_total
visibility_score
scale_score
completeness_score
sharpness_score
exposure_score
angle_score
passed
failure_reason
before_or_after
timestamp
```

---

## 14.3 detection_result.csv

```text
run_id
timestamp
image_path
debug_image_path
object_id
object_class
detector_mode
bbox_x
bbox_y
bbox_w
bbox_h
confidence
pose_source
estimated_x
estimated_y
estimated_z
truth_x
truth_y
truth_z
pose_error
detection_success
failure_reason
```

---

## 14.4 nav_result.csv

```text
run_id
goal_id
goal_type
target_x
target_y
target_yaw
arrived_x
arrived_y
arrived_yaw
position_error
yaw_error
navigation_success
navigation_time
path_length
failure_reason
timestamp
```

---

## 14.5 reacquisition_result.csv

```text
run_id
object_id
object_class
inspection_item
failure_reason
old_score
new_score
score_gain
reacquisition_goal_x
reacquisition_goal_y
reacquisition_goal_yaw
reacquisition_success
num_attempts
motion_cost
expected_gain
actual_gain
timestamp
```

---

## 14.6 viewpoint_candidates.csv

用于证明补采点不是随便选的。

```text
run_id
reacq_id
candidate_id
object_id
inspection_item
candidate_x
candidate_y
candidate_yaw
expected_gain
motion_cost
collision_risk
view_invalid_penalty
total_score
selected
filtered_reason
```

---

## 14.7 quality_breakdown.csv

用于画质量评分分解图。

```text
run_id
object_id
inspection_item
image_path
visibility_score
scale_score
completeness_score
sharpness_score
exposure_score
angle_score
q_total
passed
```

---

# 15. 必须生成的论文图

## Figure 1：system_pipeline.png

内容：

```text
语义锚点检测
→ 局部巡检坐标系
→ 初始巡检点生成
→ 导航采图
→ 证据质量评价
→ 主动补采
→ 证据报告
```

用途：

```text
Method 总体框架图
```

---

## Figure 2：scene_overview.png

内容：

```text
Gazebo 场景
UGV Rover
轮胎
轮挡
起落架
地面线
遮挡物
光源
初始巡检点
补采点
```

要求：

```text
俯视图 + 斜视图各一张
目标标注清楚
初始点和补采点颜色区分
```

---

## Figure 3：semantic_detection_examples.png

内容：

```text
tire bbox
wheel_chock bbox
ground_line bbox
landing_gear bbox
confidence
```

用途：

```text
证明 bbox 来自图像检测
```

---

## Figure 4：evidence_quality_demo.png

内容：

```text
原始图像
bbox
visibility
scale
completeness
sharpness
exposure
angle
Q_total
passed / failed
failure_reason
```

用途：

```text
解释证据质量评价模型
```

---

## Figure 5：reacquisition_before_after_cases.png

必须包含 4 组案例：

```text
遮挡补采
目标太小补采
角度不好补采
曝光异常补采
```

每组格式：

```text
左：补采前，Q_before，failure_reason
右：补采后，Q_after，Delta_Q
```

这是最重要的论文图之一。

---

## Figure 6：viewpoint_selection_demo.png

内容：

```text
目标位置
候选补采点
被过滤的候选点
最终选择点
机器人轨迹
```

用途：

```text
证明补采点是通过候选评估选出来的，不是随机点
```

---

## Figure 7：trajectory_comparison.png

内容：

```text
Fixed 路径
Random Reacq 路径
Ours 路径
初始巡检点
补采点
```

用途：

```text
说明不同方法的行为差异
```

---

## Figure 8：ecr_comparison.png

内容：

```text
Fixed
Fixed + Quality
Random Reacq
Ours
```

指标：

```text
Evidence Coverage Rate
```

要求：

```text
柱状图
显示均值 ± 标准差
每个场景单独一组
总体平均一组
```

---

## Figure 9：mean_quality_comparison.png

内容：

```text
不同方法的平均 Q 分数
```

---

## Figure 10：quality_gain_comparison.png

内容：

```text
Q_before
Q_after
Delta_Q
```

展示：

```text
遮挡
目标太小
曝光异常
角度不好
```

---

## Figure 11：reacquisition_count_time_tradeoff.png

内容：

```text
补采次数
巡检时间
移动距离
```

用途：

```text
回应审稿人质疑：是不是靠无限多拍提升结果？
```

---

## Figure 12：ablation_results.png

内容：

```text
Ours
w/o semantic anchors
w/o quality scoring
w/o active reacquisition
close-only reacquisition
```

指标：

```text
ECR
Mean_Q
RecoveryRate
```

---

## Figure 13：threshold_sensitivity.png

内容：

```text
threshold = 0.65 / 0.70 / 0.75 / 0.80
```

展示：

```text
ECR 随阈值变化
补采次数随阈值变化
```

---

## Figure 14：failure_cases.png

内容：

```text
补采仍失败案例
检测失败案例
导航失败案例
误评分案例
```

用途：

```text
Discussion 部分
```

不要只保存成功案例。

---

# 16. 必须生成的论文表格

## Table 1：实验配置表

```text
场景名称
目标数量
检查项数量
失败类型
运行次数
方法
```

---

## Table 2：主要结果表

字段：

```text
Method
ECR ↑
Mean_Q ↑
RecoveryRate ↑
Num_Reacq ↓
Inspection_Time ↓
Travel_Distance ↓
NavSuccess ↑
```

每个值：

```text
mean ± std
```

---

## Table 3：场景分解结果表

按场景统计：

```text
basic
occlusion
lighting
scale_angle
mixed_challenge
shifted_layout
```

---

## Table 4：消融实验表

```text
Ours
w/o semantic anchors
w/o quality scoring
w/o active reacquisition
close-only reacquisition
```

---

## Table 5：检测与 pose 误差表

```text
Class
Detection Precision
Detection Recall
Mean Confidence
Pose Error
```

如果不做完整 precision/recall，也至少统计：

```text
Detection Success Rate
False Detection Count
Miss Detection Count
Pose Error
```

---

## Table 6：失败案例表

```text
Failure Type
Count
Recovered Count
Recovery Rate
Example Image
```

---

# 17. 自动汇总脚本要求

必须实现：

```text
airport_inspection_tools/aggregate_results.py
airport_inspection_tools/generate_paper_figures.py
airport_inspection_tools/generate_tables.py
airport_inspection_tools/select_representative_cases.py
airport_inspection_tools/validate_experiment_completeness.py
```

---

## 17.1 aggregate_results.py

功能：

```text
扫描 experiment_data/*
合并 experiment_result.csv
合并 evidence_detail.csv
合并 detection_result.csv
合并 nav_result.csv
合并 reacquisition_result.csv
生成 all_results.csv
```

输出：

```text
experiment_data/all_results/all_results.csv
experiment_data/all_results/all_evidence_detail.csv
experiment_data/all_results/all_detection_result.csv
experiment_data/all_results/all_nav_result.csv
experiment_data/all_results/all_reacquisition_result.csv
```

---

## 17.2 generate_paper_figures.py

功能：

```text
读取 all_results
生成所有论文图
```

输出：

```text
experiment_data/all_results/figures/
```

---

## 17.3 generate_tables.py

功能：

```text
生成论文表格 CSV 和 Markdown
```

输出：

```text
experiment_data/all_results/tables/
```

---

## 17.4 select_representative_cases.py

功能：

```text
自动挑选最典型的补采前后案例
```

挑选规则：

```text
Delta_Q 最大的遮挡案例
Delta_Q 最大的尺度案例
Delta_Q 最大的曝光案例
Delta_Q 最大的角度案例
补采失败案例
检测失败案例
```

输出：

```text
experiment_data/all_results/representative_cases/
```

---

## 17.5 validate_experiment_completeness.py

功能：

检查是否缺数据。

必须检查：

```text
是否达到 80 runs
每个 run 是否有 experiment_result.csv
每个 run 是否有 evidence_detail.csv
每个 run 是否有 inspection_report.md
每个 run 是否有 raw image
每个 run 是否有 debug bbox image
每个 run 是否有 nav_result.csv
每个 run 是否有 reacquisition_result.csv
是否有 all_results.csv
是否有论文图
```

输出：

```text
experiment_data/all_results/completeness_report.md
```

如果不完整，必须列出缺失项。

---

# 18. 每个任务的验收标准

## Task 1：V2 图像检测完整 18 项

验收：

```text
18 项全部有记录
每项有 raw image
每项有 debug bbox image 或检测失败记录
每项有 q_total
每项有 passed / failed
生成 inspection_report.md
```

不要求全部通过。

---

## Task 2：低质量场景触发

验收：

```text
遮挡失败至少 3 个
尺度失败至少 3 个
曝光失败至少 3 个
角度失败至少 3 个
failure_reason 正确记录
```

---

## Task 3：主动补采成功

验收：

```text
每类失败至少 3 个补采案例
Q_after > Q_before 的比例 > 80%
平均 Delta_Q > 0.20
补采点可视化成功
Nav2 到达补采点
```

---

## Task 4：主方法对比跑通

验收：

```text
Fixed 跑通
Fixed+Quality 跑通
Random Reacq 跑通
Ours 跑通
每种方法至少 1 次完整 run
```

---

## Task 5：80 次实验完成

验收：

```text
4 scenes × 4 methods × 5 seeds = 80 runs
所有 run 有完整目录
所有 CSV 可合并
all_results.csv 生成
```

---

## Task 6：论文图表生成

验收：

```text
至少生成 Figure 1~14 中的 10 张
必须包含 Figure 5、Figure 8、Figure 10、Figure 12、Figure 14
至少生成 Table 1~6 中的 4 张
必须包含 Table 2 和 Table 4
```

---

## Task 7：统计与显著性分析

验收：

```text
mean ± std
95% CI
Ours vs baseline 对比
p-value 或至少明确统计差异
```

---

## Task 8：真机迁移准备

验收：

```text
所有话题名可配置
所有 frame 名可配置
所有相机参数可配置
不写死 Gazebo 真值
提供 real_robot_config_template.yaml
提供 sim_to_real_checklist.md
```

---

# 19. 真机迁移准备

完成仿真后，必须生成：

```text
experiment_data/all_results/sim_to_real/
├── sim_to_real_checklist.md
├── real_robot_config_template.yaml
├── sensor_topic_mapping.yaml
├── camera_calibration_requirements.md
├── field_test_protocol.md
└── risk_and_limitations.md
```

## 19.1 sim_to_real_checklist.md

必须包含：

```text
真实 UGV Rover 是否能发布相机图像
是否能发布深度图
是否能发布雷达
是否有 /odom
是否有 /tf
Nav2 是否能运行
相机标定是否完成
颜色检测是否需要重新调参
证据质量阈值是否需要重新标定
```

## 19.2 real_robot_config_template.yaml

包含：

```yaml
topics:
  image: ""
  camera_info: ""
  depth: ""
  scan: ""
  odom: ""
  cmd_vel: ""
frames:
  map: "map"
  odom: "odom"
  base: "base_link"
  camera: ""
  laser: ""
thresholds:
  evidence_pass: 0.75
  evidence_suspect: 0.50
```

---

# 20. 最终交付物

V2.2 完成时，必须交付：

```text
1. 可运行代码
2. 80+ 次实验数据
3. all_results.csv
4. all_evidence_detail.csv
5. all_detection_result.csv
6. all_reacquisition_result.csv
7. 论文图 Figure 1~14
8. 论文表 Table 1~6
9. inspection_report 示例
10. representative_cases 图片集
11. failure_cases 图片集
12. completeness_report.md
13. sim_to_real_checklist.md
14. final_experiment_summary.md
```

---

# 21. final_experiment_summary.md 必须包含

```text
项目目标
实验平台
检测模式
场景设置
方法设置
实验次数
主要指标
主要结果
补采前后提升
baseline 对比
消融实验结果
阈值敏感性结果
失败案例
局限性
真机迁移计划
下一步建议
```

并且必须明确回答：

```text
V2.2 是否达到 90 分仿真交付标准？
哪些项已完成？
哪些项未完成？
能否进入真机验证？
如果不能，还差什么？
```

---

# 22. 禁止事项

```text
1. 不要把 V1 真值实验当主结果
2. 不要只展示 18/18 全通过
3. 不要只展示成功案例
4. 不要没有 baseline
5. 不要没有消融
6. 不要没有重复实验
7. 不要没有统计汇总
8. 不要没有补采前后图
9. 不要没有失败案例
10. 不要把颜色检测吹成强视觉模型
11. 不要宣称真实机场部署
12. 不要只给终端输出，不保存文件
13. 不要让实验结果无法复现
14. 不要写死 Gazebo-only 逻辑导致无法迁移真机
```

---

# 23. 立即执行顺序

现在从当前 V2 状态开始，按下面顺序执行：

```text
Step 1：检查当前 V2 已有代码和数据目录
Step 2：补齐 ExperimentLogger
Step 3：补齐 detection_result.csv 和 debug bbox 保存
Step 4：让 V2 完整跑 18 项
Step 5：构造 4 个失败场景
Step 6：让主动补采在 4 类失败上成功
Step 7：实现 4 个主方法
Step 8：跑每种方法 1 次 smoke
Step 9：跑 80 次实验
Step 10：聚合 all_results.csv
Step 11：生成论文图表
Step 12：做消融实验
Step 13：做阈值敏感性分析
Step 14：生成 representative_cases
Step 15：生成 final_experiment_summary.md
Step 16：生成 sim_to_real_checklist
```

每完成一步，必须输出：

```text
完成内容
生成文件
核心指标
是否达到验收标准
如果未达到，缺口是什么
下一步计划
```

不要跳步骤。
不要直接进入真机。
V2.2 仿真没有达到验收前，不允许宣布可以上真机。

---

# 24. 90分标准最终判定

如果满足以下条件，判定为 90 分仿真结果：

```text
[ ] V2 图像 bbox 检测完整接入
[ ] 完整 18 项检查可运行
[ ] 4 个主场景完成
[ ] 4 个主方法完成
[ ] 至少 80 次实验完成
[ ] 主动补采平均 Delta_Q > 0.20
[ ] 补采成功率 > 80%
[ ] Ours 的 ECR 高于所有 baseline
[ ] Random Reacq 不如 Ours
[ ] 有消融实验
[ ] 有阈值敏感性实验
[ ] 有统计汇总
[ ] 有补采前后图
[ ] 有失败案例图
[ ] 有论文主图和主表
[ ] 有 completeness_report.md
[ ] 有 final_experiment_summary.md
[ ] 有 sim_to_real_checklist.md
```

如果只满足功能跑通，但没有 baseline、统计、图表、消融和失败分析，最多算 60~70 分。
如果有 80 次实验和主图表，但没有消融和阈值分析，最多算 80 分。
如果完整满足上述清单，才算 90 分仿真交付版。

你现在不要再以“能跑通”为目标，而是以“能写进小论文实验部分”为目标。每个功能必须同时产生日志、CSV、图片、报告和可复现实验结果。完成 V2.2 前不要建议我直接上真机。
