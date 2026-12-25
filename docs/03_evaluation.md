# 03 · Evaluation

[Home](../README.md) · [中文](#中文) · [Recordings](recordings.md) · [Next · Offline setup](04_environment_setup.md)

Each policy has 20 reported starts per task. One completion changes the rate by five percentage points. The policies all used wrist force and torque. They differed in pretraining, inputs and action decoding, so these comparisons cannot isolate the effect of touch alone.

| Task | π₀.₅ | ForceVLA | LingBot-VLA + Touch |
| --- | ---: | ---: | ---: |
| Door traversal | 4/20 | 8/20 | **12/20** |
| Bin transfer | 3/20 | 5/20 | **6/20** |
| Dishwasher unloading | 1/20 | **2/20** | **2/20** |

## Reading stage counts

- **Door.** The stages are open, handoff and passage. ForceVLA and LingBot-VLA + Touch each reached handoff 16 times. Passage counts of 8 and 12 distinguish what happened after handoff.
- **Bin.** The sequence is grasp, extract, carry and place. For LingBot-VLA + Touch the counts drop from 17 to 9 to 8 to 6. Compare the [grasp retry](../replay/media/retry.mp4) with the motion of the bin itself.
- **Dishwasher.** Opening, pulling, lifting and closing are counted independently. ForceVLA reached the rack criterion 19 times, secured the plate twice and closed the door 12 times. Only two trials met the full task criterion. The [rack examples](../replay/media/rack.mp4) illustrate how contact and displacement can differ.

## Evidence

The [completion counts](../replay/data/trials.csv) and [stage counts](../replay/data/stages.csv) are transcriptions of Chapter 7 of Rui Xue’s *Force and Tactile Feedback in Mobile Bimanual Manipulation*, thesis draft v17. They are not recomputed from this video collection. Archive reviews used different selections and scoring criteria. A one-to-one match between the clips and the thesis evaluation groups has not been established.

Door and bin counts track successive stages. Dishwasher events are counted independently. A door can close after the plate slips. Only the last column of the dishwasher analysis reports full completion.

[Demonstration totals](../replay/data/dataset.csv) count accepted demonstrations. They cannot determine the success rate of the collection process. The three replay exports illustrate the available channels. Their durations do not represent average task lengths.

## 中文

每项任务中，每个策略的统计分母为 20 次，成功一次对应 5 个百分点。三个策略都使用双腕力和力矩，预训练、输入表示与动作解码也有差异。比较的是各策略的整体表现，不能据此单独估计触觉带来的增益。

- **开门**按开门、换手、通行依次统计。ForceVLA 和 LingBot-VLA + Touch 各有 16 次换手成功，最终分别有 8 次和 12 次通过门框。
- **搬箱**按抓取、抽出、搬运、放置统计。LingBot-VLA + Touch 依次有 17、9、8、6 次达标，最多的损失发生在抓住到抽出之间。
- **取盘**的开门、拉篮、提盘和关门独立计数。ForceVLA 有 19 次拉篮达标、2 次稳稳提起餐盘、12 次关门。取盘失败后也可能关门，整项成功要看 `completion`，共 2 次。

[完成率](../replay/data/trials.csv)和[分阶段计数](../replay/data/stages.csv)来自 Rui Xue 硕士论文 v17 第七章。录像来自不同历史批次，筛选与判分口径有差异，无法逐条对应到论文评测组。320 条是验收入库的示教总数，不能用来计算数据采集成功率。

[下一篇 · 离线回放](04_environment_setup.md#中文)
