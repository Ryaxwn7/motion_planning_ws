# EDT-FMM 计算与代价符号说明

本文档给出 `fm2_gather` 中地图离散化、障碍距离计算、Fast Marching传播和聚集代价的符号定义。公式按当前实现描述；其中代码中的障碍距离传播是八邻域图距离近似，不能与精确欧氏距离变换混为一谈。

## 1. 地图与栅格坐标

定义二维栅格集合

\[
\mathcal G=\{(i,j)\mid 0\le i<N_x,\;0\le j<N_y\},
\]

其中，\(N_x,N_y\) 分别为地图宽、高方向的栅格数，\(h\) 为栅格分辨率，地图原点为 \(\mathbf o=(o_x,o_y)^\mathsf T\)。索引 \((i,j)\) 对应的栅格中心世界坐标为

\[
\mathbf x_{i,j}=\begin{bmatrix}o_x+(i+\tfrac12)h\\o_y+(j+\tfrac12)h\end{bmatrix}.
\]

占据状态记为 \(O_{i,j}\)：障碍格为 1，可通行格为 0。机器人 \(r\) 的离散起点记作 \(\mathbf s_r=(i_r,j_r)\)。注意：当前 `m2world()` 使用上述中心坐标式，而 `world2m()` 使用 `round((x-o_x)/h)`；这两种转换在地图原点表示栅格角点时并不严格互逆，论文中的坐标映射宜按已确认的地图原点语义统一。

## 2. 障碍距离场（代码中的 EDT 近似）

障碍索引集合为

\[
\mathcal O=\{(p,q)\in\mathcal G\mid O_{p,q}=1\}.
\]

以障碍格为零距离源，代码用 Dijkstra 优先队列在八邻域传播。令 \(D_{i,j}\) 表示从障碍集合到格 \((i,j)\) 的最短八邻域路径长度，则

\[
D_{i,j}=\min_{(p,q)\in\mathcal O}\;\min_{\pi:(p,q)\leadsto(i,j)}
\sum_{(u,v)\to(u',v')\in\pi} h\sqrt{(u'-u)^2+(v'-v)^2},
\]

其中每一步只允许水平、垂直或对角相邻。因此直移代价为 \(h\)，对角移动代价为 \(\sqrt2h\)。这是一种八邻域 chamfer/网格路径距离近似；精确的中心点欧氏距离应为

\[
D^{\mathrm{E}}_{i,j}=h\min_{(p,q)\in\mathcal O}\sqrt{(i-p)^2+(j-q)^2},
\]

通常 \(D_{i,j}\ne D^{\mathrm E}_{i,j}\)。空间任务中，候选格筛选条件为可通行且 \(D_{i,j}\ge d_{\min}\)，其中 \(d_{\min}\) 对应参数 `space_min_obstacle_distance`。

## 3. FMM 的 Eikonal 更新

FMM 求解到达时间场 \(T(\mathbf x)\)。令 \(F_{i,j}>0\) 为格点传播速度（代码中为 cell velocity），则连续 Eikonal 方程为

\[
\|\nabla T(\mathbf x)\|F(\mathbf x)=1,
\qquad\text{或}\qquad \|\nabla T(\mathbf x)\|=\frac1{F(\mathbf x)}.
\]

对待更新格 \((i,j)\)，每个坐标方向取已冻结邻点的最小到达值 \(a_k\)。设参与更新的方向数为 \(m\le2\)，均匀网格步长为 \(h\)。`solveEikonal()` 形成的二次方程为

\[
\sum_{k=1}^{m}(T_{i,j}-a_k)^2=\frac{h^2}{F_{i,j}^2}.
\]

取较大的根作为更新值：

\[
T_{i,j}=\frac{\sum_k a_k+\sqrt{(\sum_k a_k)^2-m\left(\sum_k a_k^2-\frac{h^2}{F_{i,j}^2}\right)}}{m}.
\]

若判别式为负，代码退化到最小有效邻点的单方向更新。障碍格或速度为零的格不进入窄带更新。FMM 按窄带中最小到达值逐格冻结并继续更新邻居。

### FM2* 启发项

在启用 star 模式时，代码在 Eikonal 更新值上增加启发项。对单起点模式，预计算的网格距离为起点与目标索引差的欧氏范数；记该距离为 \(H_{i,j}\)，则

\[
T^*_{i,j}=T_{i,j}+\frac{H_{i,j}}{F_{i,j}}.
\]

该项是 FM2* 的更新启发量。当前预计算距离使用索引单位，表达为物理长度时应乘以 \(h\)；复述实现公式时须说明所用速度、网格长度单位保持一致。多起点路径会走不同初始化分支，不能不加区分地将单起点启发式套用于所有情况。

## 4. 速度场与代价

记 \(F^{(r)}_{i,j}\) 为机器人 \(r\) 使用的速度图。速度图由 `FastMarching2` 的速度配置（速度尺度、速度剖面、机器人半径、速度模式及 sigmoid 参数）生成；机器人级动态障碍层可进一步修改其速度图。可通行区域上的传播时间可解释为慢度沿路径积分：

\[
T_r(\mathbf q)\approx\min_{\gamma:\,\mathbf s_r\leadsto\mathbf q}
\int_\gamma \frac{1}{F^{(r)}(\mathbf x)}\,\mathrm ds.
\]

其中 \(\mathbf q\) 是候选聚集栅格，\(T_r(\mathbf q)\) 是机器人 \(r\) 到达该格的 FMM 值。融合代价场对每格取各机器人到达值的最大值：

\[
C_{\mathrm{gather}}(\mathbf q)=\max_{r\in\{1,\ldots,R\}}T_r(\mathbf q).
\]

这表示以最晚到达机器人时间作为聚集代价。空间任务仅在满足障碍距离约束的候选集合 \(\mathcal Q_{\mathrm{space}}=\{\mathbf q:O_{\mathbf q}=0,\;D_{\mathbf q}\ge d_{\min}\}\) 上赋值该最大到达时间，其余格不作为空间候选点。

聚集中心（目标栅格）由最小总代价选出：

\[
\mathbf q^*=\arg\min_{\mathbf q\in\mathcal Q} C_{\mathrm{gather}}(\mathbf q),
\qquad C^*=C_{\mathrm{gather}}(\mathbf q^*),
\]

其中 \(\mathcal Q\) 是当前任务允许参与选择的栅格集合。对 `space` 任务，它是上述障碍距离约束候选集合。最终还会调用 `SpaceInflation` 对聚集代价场作空间膨胀处理，因此若讨论最终选点，应将膨胀后的场记为 \(\widetilde C_{\mathrm{gather}}\)，并以其最小值确定 \(\mathbf q^*\)。

## 5. 符号表

| 符号 | 含义 |
|---|---|
| \(N_x,N_y\) | 栅格地图宽、高方向栅格数 |
| \(h\) | 栅格分辨率/叶片尺寸 |
| \((i,j)\), \(\mathbf q\) | 栅格索引 |
| \(\mathbf x_{i,j}\) | 栅格中心的连续世界坐标 |
| \(O_{i,j}\), \(\mathcal O\) | 占据状态、障碍栅格集合 |
| \(D_{i,j}\) | 八邻域障碍距离传播得到的近似距离 |
| \(D^{\mathrm E}_{i,j}\) | 栅格中心间的精确欧氏距离变换定义 |
| \(d_{\min}\) | 空间任务的最小障碍距离阈值 |
| \(R\), \(r\) | 机器人总数、机器人编号 |
| \(\mathbf s_r\) | 机器人 \(r\) 的离散起点 |
| \(F^{(r)}_{i,j}\) | 机器人 \(r\) 在栅格处的传播速度 |
| \(T_r(\mathbf q)\) | FMM 计算的机器人到达时间/代价值 |
| \(a_k,m\) | 各坐标方向最小冻结邻点到达值、有效方向数 |
| \(H_{i,j}\) | FM2* 启发距离 |
| \(C_{\mathrm{gather}}\) | 多机器人到达时间最大值构成的融合代价 |
| \(\mathbf q^*,C^*\) | 最优聚集栅格及其代价 |

## 6. 与实现对应的源文件

- `src/fm2_gather/src/fm2_gather_node.cpp`：八邻域障碍距离传播、候选格筛选、FMM 调用、最大到达时间融合及聚集代价最小化。
- `src/fm2_gather/include/fastmarching/fm2/fastmarching2star.hpp`：FM2* 距离启发项及 Eikonal 离散更新。
- `src/fm2_gather/include/fastmarching/ndgridmap/ndgridmap.hpp`：栅格索引和线性索引转换、网格叶片尺寸。
