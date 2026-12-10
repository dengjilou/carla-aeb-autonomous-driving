# OpenDD 环岛汇入：降速阈值如何影响待复核名单？

从原始 SQLite 轨迹库重算同一环岛 rdb5 的 60 段既有记录。固定车辆配对、不同来向条件、过区时间间隔与连续 1 s 降速窗口，仅改变速度来源及降速阈值。不同来向且过区间隔在 0–2 s 的配对直接入选，其他不同来向配对在任一车辆达到降速阈值时入选。位置差分在相邻时刻的中点计算速度，50 ms 插值网格以记录时间零点为基准。三种速度各自搜索原有观测时段内的最大降速，比较未舍入数值。

## 30 段主分析，88 对车辆

[打开 15 个敏感片段的轨迹与速度图册](gallery/README.md) · [直接查看 rdb5_379 第 6 对车辆](gallery/rdb5_379_6.png)

### 固定同一辆车与同一秒

在 15 对敏感片段中，依次用每种方法的原始峰值选定车辆和一秒窗口。固定车辆、固定起止时刻，在线段内部线性插值复算三种速度的降幅，负降幅记零。遇到缺口或端点超出该方法的观测范围，结果留空。135 项组合中 123 项可复算，45 个方法自身的窗口均复现原峰值。

50 ms 位置差分选出的 15 个窗口全部有三种速度覆盖，因此用这组作汇总。各方法独立选择车辆和窗口时，数据库 V、原始位置差分、50 ms 重采样差分分别有 0、9、6 对达到 1.0 m/s；固定后为 0、8、6 对。rdb5_372 第 4 对的原始位置差分在同一辆车上从独立最优窗口的 1.0552 降至共同窗口的 0.9471 m/s，筛选决定随时间窗口改变。

在 rdb5_379 第 6 对，三种方法的峰值都出现在车辆 60873。固定 504.025–505.025 s 时，三种降速分别为 0.9001、1.0637、0.9957 m/s，只有原始位置差分达到阈值。即使固定车辆和窗口，这个片段的筛选决定依然随速度算法变化。上述计数只针对预先筛出的 15 对敏感片段。

![同车同一秒的速度曲线和降速](same_window.png)

[逐窗口明细](same_window.csv) · [计算代码](same_window.py)。复用下方的数据库路径和 roundabout 依赖，执行 `PYTHONPATH="$PWD/roundabout" MPLBACKEND=Agg python same_window.py "$DB" same_window.csv`，同时生成示例图。

| 1 s 降速阈值（m/s） | 数据库速度 V | 原始位置差分 | 50 ms 重采样位置差分 |
|---:|---:|---:|---:|
| 0.8 | 14 | 22 | 18 |
| 0.9 | 11 | 20 | 17 |
| 1.0 | 7 | 16 | 13 |
| 1.1 | 7 | 15 | 10 |
| 1.2 | 7 | 13 | 8 |

7 对在全部 15 种设置下入选，其中 6 对满足短间隔条件。另 1 对 rdb5_377 #6 靠降速条件持续入选。15 对随设置改变，66 对始终未入选。以 rdb5_379 #6 为例，两车通过间隔为 3.51 s，按三种方法算得的最大降速分别为 0.9185、1.1077、0.9957 m/s。在 1.0 m/s 阈值下仅原始位置差分将它选入；在 0.9 m/s 下三种方法均选入。该片段适合人工复查速度曲线与轨迹。

另两批分别有 13 对和 14 对车辆，各有 1 对始终入选、1 对随设置改变。三批共 115 对。1.0 m/s 设置下，三批所有逐对决定都与已存档基线相同。本次比较衡量筛选规则对复核工作量的影响。交通风险准确率需要人工标注，跨场地表现需要其他环岛数据。

[逐对峰值与冻结判定](pairs.csv) · [各阈值汇总与三类名单](results.json) · [原环岛项目](https://github.com/dengjilou/roundabout-conflict-mining/tree/481cee2eae3db295ab408d5b41b4c7854888c5ef)

## 从逐对数据复算

### 固定同一辆车、同一秒后，115 对里有多少改变判定？

把 50 ms 重采样法选中的车辆和一秒窗口固定下来，让三种速度来源都在该车、该时段上计算降速。沿用原有复核规则和 1.0 m/s 阈值，覆盖开发批 13 对、早期批 14 对、留出批 88 对。各方法独立选峰与固定窗口的结果如下。

| 速度来源 | 原先入选 | 固定窗口后入选 | 固定窗口速度缺失 | 最终无法判定 |
|---|---:|---:|---:|---:|
| 数据库速度 V | 9 | 9 | 7 | 1 |
| 原始位置差分 | 19 | 17 | 3 | 0 |
| 50 ms 重采样位置差分 | 15 | 15 | 0 | 0 |

原始位置差分少选两对。开发批 `rdb5_334#3` 的一秒降速从 1.073 变为 0.835 m/s，留出批 `rdb5_372#4` 从 1.055 变为 0.947 m/s。此前检查的 15 对只包含后者。该对照同时固定了车辆和时间，两者各自的贡献尚未拆分。50 ms 方法本身选定窗口，因此它的 15 对保持一致也是复算校验。

窗口缺少连续数据时保留空值。进口方向和通过间隔足以决定部分工况是否进入复核，只有 `rdb5_380#1` 的数据库速度缺失使最终结果无法判定。表中的入选数衡量人工复核工作量；评估漏检或误报仍需要独立标注。

[345 条逐窗口记录](full_windows.csv) · [复核统计脚本](full_review.py)。从本目录执行 `python full_review.py` 可复算上表。使用下文的原始数据库、roundabout 依赖、NumPy 和 Matplotlib 可重新提取全部窗口：

```bash
PYTHONPATH="$PWD/roundabout" MPLBACKEND=Agg python same_window.py "$DB" full_windows.csv --all-pairs
```

### 复算原有阈值实验

从本目录运行，Python 3.10 及以上，仅用标准库。

```bash
python evaluate.py pairs.csv reproduced.json
```

## 从原始 SQLite 再做一次

从本目录执行 Bash 命令。将 DB 设置为本地 OpenDD rdb5 SQLite 的绝对路径。

```bash
set -e
git clone https://github.com/dengjilou/roundabout-conflict-mining.git roundabout
git -C roundabout checkout --detach 481cee2eae3db295ab408d5b41b4c7854888c5ef
mkdir -p audits
for group in development earlier heldout; do
  PYTHONPATH="$PWD/roundabout" python audit_speed_source.py "$DB" "audits/$group.json" --cohort "$group"
done
python prepare.py audits regenerated.csv
python evaluate.py regenerated.csv reproduced.json
```

安装 Matplotlib 与 NumPy 后，可在同一目录从原始数据库生成图册。程序重新计算图中的一秒降速，并逐项核对已发布的逐对峰值。

```bash
PYTHONPATH="$PWD/roundabout" MPLBACKEND=Agg python case_gallery.py "$DB" gallery
```
