# TVDF-Quad: A Full-Pose Control Framework for a Fully Actuated Thrust-Vectoring Ducted-Fan Quadrotor Under Actuator Constraints

（TVDF-Quad 全位姿控制：模型、控制與控制分配）

> 慣例：本文採用 z 軸朝上的右手座標系（與座標定義圖一致）。PX4 實作使用 NED / FRD，兩者以 $T=\mathrm{diag}(1,-1,-1)$ 互換，分配器內部的 `coord_trans` 即是此轉換。推力器位置參數 `CA_MDi_PX`、`CA_MDi_PY` 是分配器內部的 FLU 座標。
> 符號：$\mathbf e_3=[0,0,1]^\top$；$[\cdot]_\times$ 為叉積反對稱矩陣，$(\cdot)^\vee$ 為其反運算；$R_x,R_y,R_z$ 為基本旋轉矩陣；$i=1,\dots,N$（$N=4$）為推力器編號。

---

## 1 Modeling

### 1.1 座標系定義
| 座標系 | 原點 | 說明 |
|---|---|---|
| 世界座標 $\mathcal F_\mathcal W=\{O_W;X_W,Y_W,Z_W\}$ | 固定點 | 慣性座標，$Z_W$ 朝上 |
| 機體座標 $\mathcal F_\mathcal B=\{O_B;X_B,Y_B,Z_B\}$ | 整機質心 | $X_B$ 指向機頭，$Z_B$ 朝上 |
| 推力器機體座標 $\mathcal F_{\mathcal B_i}$ | 第 $i$ 個推力器的萬向架中心 $O_{B_i}$ | 固定在機體上，僅相對 $\mathcal F_\mathcal B$ 繞 $Z$ 軸偏轉安裝角 $\psi_i$ |
| 推力器驅動器座標 $\mathcal F_{\mathcal A_i}$ | 同 $O_{B_i}$ | 隨兩軸舵機轉動，$Z_{A_i}$ 為推力方向 |

### 1.2 座標轉換
$$
{}^{W}\!R_{B}=R\in SO(3),\qquad
{}^{B}\!R_{B_i}=R_z(\psi_i),\qquad
{}^{B_i}\!R_{A_i}(\eta_{x,i},\eta_{y,i})=R_y(\eta_{y,i})\,R_x(\eta_{x,i}),
$$
$$
{}^{B}\mathbf p_{B_i}=\mathbf r_i=[x_i,\ y_i,\ z_i]^\top ,
\qquad
{}^{W}\!R_{A_i}=R\,R_z(\psi_i)\,R_y(\eta_{y,i})\,R_x(\eta_{x,i}).
$$
實作中 $\psi_i=\tfrac{\pi}{2}\,\mathrm{AZ}_i$（`CA_MDi_AZ`，目前為 0），$\mathbf r_i=(\pm l_x,\pm l_y,0)$，$l_x=l_y=0.16$ m（`CA_MDi_PX/PY/PZ`）。

### 1.3 推力向量與萬向架角度
第 $i$ 個推力器的推力大小為 $T_i$，方向為 $Z_{A_i}$。在 $\mathcal F_{\mathcal B_i}$ 中：
$$
\mathbf f_i=T_i\,R_y(\eta_{y,i})R_x(\eta_{x,i})\,\mathbf e_3
=T_i\begin{bmatrix}\cos\eta_{x,i}\sin\eta_{y,i}\\ -\sin\eta_{x,i}\\ \cos\eta_{x,i}\cos\eta_{y,i}\end{bmatrix},
\qquad
T_{\min}\le T_i\le T_{\max},\quad |\eta_{x,i}|\le\sigma_x,\quad |\eta_{y,i}|\le\sigma_y .
$$
在機體座標中為 ${}^{B}\mathbf f_i=R_z(\psi_i)\,\mathbf f_i$。由此 $|f_x|/f_z=\tan\eta_y$（平面邊界）、$|f_y|/\sqrt{f_x^2+f_z^2}=\tan|\eta_x|$（二次錐邊界）。

### 1.4 Control effectiveness matrix 與 wrench mapping
將四個推力向量疊成虛擬力向量 $\mathbf f=[\mathbf f_1^\top,\dots,\mathbf f_N^\top]^\top\in\mathbb R^{3N}$，機體的總力與總力矩為
$$
\mathbf F_B=\sum_{i=1}^{N}R_z(\psi_i)\mathbf f_i,\qquad
\boldsymbol\tau_B=\sum_{i=1}^{N}\Big([\mathbf r_i]_\times R_z(\psi_i)\mathbf f_i+\kappa_i\,k_m\,R_z(\psi_i)\mathbf f_i\Big),
$$
其中 $\kappa_i=\pm1$ 為螺旋槳轉向、$k_m$ 為反扭矩係數。寫成線性形式：
$$
\mathbf u\triangleq\begin{bmatrix}\mathbf F_B\\ \boldsymbol\tau_B\end{bmatrix}=M\,\mathbf f,\qquad
M=\begin{bmatrix}M_f\\ M_\tau\end{bmatrix}=\begin{bmatrix}
R_z(\psi_1)&\cdots&R_z(\psi_N)\\
([\mathbf r_1]_\times+\kappa_1k_mI_3)R_z(\psi_1)&\cdots&([\mathbf r_N]_\times+\kappa_Nk_mI_3)R_z(\psi_N)
\end{bmatrix}\in\mathbb R^{6\times3N}.
$$
實作中 $M$ 不含反扭矩項（$k_m=0$），yaw 力矩完全由推力向量的切向分量產生；PX4 韌體內部的力旋量順序為 $[\boldsymbol\tau_B;\mathbf F_B]$，本文統一寫成 $[\mathbf F_B;\boldsymbol\tau_B]$。對 $\mathbf f$ 為線性，對致動器 $(T_i,\eta_{x,i},\eta_{y,i})$ 則經由 (1.3) 為非線性。

**維度與展開（$N=4$）：** $M$ 為 $6\times12$。列數 6 為 3 個力分量加 3 個力矩分量；欄數 $3N=12$，每個推力器貢獻一個 3 維推力向量。上半 $M_f\in\mathbb R^{3\times12}$ 把各推力向量轉到機體座標後加總成總力，下半 $M_\tau\in\mathbb R^{3\times12}$ 給出各推力向量對質心的力矩 $\mathbf r_i\times\mathbf f_i$：
$$
\underbrace{\begin{bmatrix}\mathbf F_B\\ \boldsymbol\tau_B\end{bmatrix}}_{6\times1}
=\underbrace{\begin{bmatrix}
R_z(\psi_1)&R_z(\psi_2)&R_z(\psi_3)&R_z(\psi_4)\\
[\mathbf r_1]_\times R_z(\psi_1)&[\mathbf r_2]_\times R_z(\psi_2)&[\mathbf r_3]_\times R_z(\psi_3)&[\mathbf r_4]_\times R_z(\psi_4)
\end{bmatrix}}_{6\times12}
\underbrace{\begin{bmatrix}\mathbf f_1\\ \mathbf f_2\\ \mathbf f_3\\ \mathbf f_4\end{bmatrix}}_{12\times1}.
$$
本機 $\psi_i=0$（$R_z=I_3$）且 $z_i=0$，故
$$
M=\begin{bmatrix}I_3&I_3&I_3&I_3\\ [\mathbf r_1]_\times&[\mathbf r_2]_\times&[\mathbf r_3]_\times&[\mathbf r_4]_\times\end{bmatrix},\qquad
[\mathbf r_i]_\times=\begin{bmatrix}0&0&y_i\\ 0&0&-x_i\\ -y_i&x_i&0\end{bmatrix},
$$
對應的純量形式為
$$
\mathbf F_B=\sum_{i=1}^{4}\mathbf f_i,\qquad
\tau_x=\sum_{i=1}^{4}y_if_{z,i},\qquad
\tau_y=-\sum_{i=1}^{4}x_if_{z,i},\qquad
\tau_z=\sum_{i=1}^{4}\big(x_if_{y,i}-y_if_{x,i}\big),
$$
即 roll、pitch 力矩來自各推力器垂直分量的差動，yaw 力矩來自水平分量的切向成分。

推力器位置與韌體編號如下。TVDF-Quad 分配器內部使用 FLU（$X$ 向前、$Y$ 向左、$Z$ 向上；推力 $f_z>0$ 朝上，控制命令經 `coord_trans` 由 FRD 轉為 FLU），所以 `CA_MDi_PX`、`CA_MDi_PY` 直接就是 FLU 座標；若以 PX4 一般的 FRD 機體座標（$Y$ 向右、$Z$ 向下）表示，$y$、$z$ 取相反號。

**FLU（本文，亦即 `CA_MDi_PX`、`CA_MDi_PY` 的數值）**

| 位置 | 推力器 $i$ | 韌體模組 | 馬達 / 舵機輸出 | $x_i$ (m) | $y_i$ (m) |
|---|---|---|---|---|---|
| 左前 | 1 | MD0 | MAIN1 / AUX1, AUX2 | $+0.16$ | $+0.16$ |
| 右前 | 2 | MD1 | MAIN2 / AUX3, AUX4 | $+0.16$ | $-0.16$ |
| 左後 | 3 | MD2 | MAIN3 / AUX5, AUX6 | $-0.16$ | $+0.16$ |
| 右後 | 4 | MD3 | MAIN4 / AUX7, AUX8 | $-0.16$ | $-0.16$ |

**FRD（PX4 一般機體座標，僅供對照）**

| 位置 | 推力器 $i$ | 韌體模組 | $x_i$ (m) | $y_i$ (m) |
|---|---|---|---|---|
| 左前 | 1 | MD0 | $+0.16$ | $-0.16$ |
| 右前 | 2 | MD1 | $+0.16$ | $+0.16$ |
| 左後 | 3 | MD2 | $-0.16$ | $-0.16$ |
| 右後 | 4 | MD3 | $-0.16$ | $+0.16$ |

兩者的 $z_i$ 皆為 0。此對應已由飛行資料驗證：FRD roll 力矩命令與 $(u_{m,1}+u_{m,3})-(u_{m,2}+u_{m,4})$ 的相關係數為 $+0.89$（往右滾時左側推力較大），pitch 力矩命令與 $(u_{m,1}+u_{m,2})-(u_{m,3}+u_{m,4})$ 為 $+0.99$（抬頭時前方推力較大）。

以 $\mathbf r_1=(l_x,l_y,0)$、$\mathbf r_2=(l_x,-l_y,0)$、$\mathbf r_3=(-l_x,l_y,0)$、$\mathbf r_4=(-l_x,-l_y,0)$（本機 $l_x=l_y=0.16$ m）代入，得到完整的矩陣（欄依序為 $f_{x,1},f_{y,1},f_{z,1},\dots,f_{x,4},f_{y,4},f_{z,4}$）：
$$
M=\left[\begin{array}{ccc|ccc|ccc|ccc}
1&0&0&1&0&0&1&0&0&1&0&0\\
0&1&0&0&1&0&0&1&0&0&1&0\\
0&0&1&0&0&1&0&0&1&0&0&1\\\hline
0&0&l_y&0&0&-l_y&0&0&l_y&0&0&-l_y\\
0&0&-l_x&0&0&-l_x&0&0&l_x&0&0&l_x\\
-l_y&l_x&0&l_y&l_x&0&-l_y&-l_x&0&l_y&-l_x&0
\end{array}\right].
$$
PX4 韌體 `ActuatorEffectivenessVTOL_TVMD::getEffectivenessMatrix()` 以相同方式（同為 FLU）建立此矩陣，只是列的順序為 $[\boldsymbol\tau_B;\mathbf F_B]$。


### 1.5 剛體運動學與動力學（SE(3) 上的牛頓–歐拉方程）
$$
\dot{\mathbf p}=\mathbf v,\qquad
m\dot{\mathbf v}=R\,\mathbf F_B-mg\,\mathbf e_3,
$$
$$
\dot R=R\,[\boldsymbol\omega]_\times,\qquad
J\dot{\boldsymbol\omega}+\boldsymbol\omega\times J\boldsymbol\omega=\boldsymbol\tau_B .
$$
整機慣量以平行軸定理計算：
$$
J=J_{\mathrm{nav}}+\sum_{i=1}^{N}\Big[J_a+m_a\big(\|\mathbf r_i\|^2I_3-\mathbf r_i\mathbf r_i^\top\big)\Big].
$$
此模型忽略萬向架與螺旋槳的動態（反作用力矩、質心移動、陀螺效應）；模擬中的 Gazebo 模型則包含這些效應。

**Twist 形式（等價的精簡寫法）。** 以機體座標速度 $\mathbf v_B=R^\top\mathbf v$ 與角速度組成 twist $\boldsymbol\xi=[\mathbf v_B;\boldsymbol\omega]\in\mathbb R^6$，並與力旋量 $\mathbf u=[\mathbf F_B;\boldsymbol\tau_B]$ 採相同順序：
$$
\dot{\mathbf p}=R\,\mathbf v_B,\qquad \dot R=R[\boldsymbol\omega]_\times,\qquad
G\,\dot{\boldsymbol\xi}=C(\boldsymbol\xi)\,\boldsymbol\xi+\mathbf u+\mathbf g_B,\qquad \mathbf u=M\mathbf f,
$$
$$
G=\begin{bmatrix}mI_3&0\\0&J\end{bmatrix},\qquad
C(\boldsymbol\xi)=\begin{bmatrix}-m[\boldsymbol\omega]_\times&0\\0&[J\boldsymbol\omega]_\times\end{bmatrix},\qquad
\mathbf g_B=\begin{bmatrix}-mg\,R^\top\mathbf e_3\\\mathbf 0\end{bmatrix}.
$$
由 $\mathbf v=R\mathbf v_B$ 得 $m\dot{\mathbf v}=R\big(m\dot{\mathbf v}_B+\boldsymbol\omega\times m\mathbf v_B\big)=R\mathbf F_B-mg\mathbf e_3$，與上式等價；以位姿矩陣 $T=\begin{bmatrix}R&\mathbf p\\0&1\end{bmatrix}\in SE(3)$ 表示，運動學為 $\dot T=T\hat{\boldsymbol\xi}$。此形式有三點性質：(i) 分配直接進入動力學，$\mathbf u=M\mathbf f$ 作用於全部六個自由度，$\operatorname{rank}M=6$ 即全驅動；(ii) $\boldsymbol\xi^\top\mathbf u$ 為推力所做的功率；(iii) $C(\boldsymbol\xi)$ 為斜對稱，$\boldsymbol\xi^\top C(\boldsymbol\xi)\boldsymbol\xi=0$，故動能 $\tfrac12\boldsymbol\xi^\top G\boldsymbol\xi$ 的變化率等於 $\boldsymbol\xi^\top(\mathbf u+\mathbf g_B)$。控制設計（第 2 章）仍使用世界座標速度的形式，使平移誤差與姿態解耦。

**外力擾動。** 加入作用於質心的外力 $\mathbf f_{\mathrm{ext}}$（世界座標）與外力矩 $\boldsymbol\tau_{\mathrm{ext}}$（機體座標），例如陣風、接觸或推動機體：
$$
m\dot{\mathbf v}=R\,\mathbf F_B-mg\,\mathbf e_3+\mathbf f_{\mathrm{ext}},\qquad
J\dot{\boldsymbol\omega}+\boldsymbol\omega\times J\boldsymbol\omega=\boldsymbol\tau_B+\boldsymbol\tau_{\mathrm{ext}},
$$
或以 twist 形式
$$
G\,\dot{\boldsymbol\xi}=C(\boldsymbol\xi)\,\boldsymbol\xi+M\mathbf f+\mathbf g_B+\mathbf w_{\mathrm{ext}},\qquad
\mathbf w_{\mathrm{ext}}=\begin{bmatrix}R^\top\mathbf f_{\mathrm{ext}}\\\boldsymbol\tau_{\mathrm{ext}}\end{bmatrix}.
$$
因為 $M$ 列滿秩，任何 $\mathbf w_{\mathrm{ext}}$ 都落在致動輸入的範圍內（matched disturbance），只要所需的補償力旋量仍在可達集合內，就能以 $\mathbf u=-\mathbf w_{\mathrm{ext}}+\cdots$ 完全抵消；超出可達集合時則由第 2 章的飽和與姿態約束調節器處理。代入第 2 章的閉迴路，(E1) 變為 $\dot{\mathbf e}_v=-K_p\mathbf e_p-K_v\mathbf e_v-\mathbf f_{\mathrm{ext}}/m$，(E2) 變為 $\dot{\mathbf e}_\omega=-k_R\mathbf e_R-K_\omega\mathbf e_\omega+J^{-1}\boldsymbol\tau_{\mathrm{ext}}$；有界的擾動使誤差一致最終有界，與 Corollary 1 的處理相同。

### 1.6 可達力空間（AFS）：橢圓錐近似
**單一推力器的精確可行集**（在 $\mathcal F_{\mathcal B_i}$，由 (1.3)）：
$$
\mathcal U_{f,i}=\Big\{\mathbf f:\ |f_x|\le f_z\tan\sigma_y,\ \ |f_y|\le\tan\sigma_x\sqrt{f_x^2+f_z^2},\ \ T_{\min}\le\|\mathbf f\|\le T_{\max}\Big\}.
$$
**整機 AFS 的橢圓錐近似**（$s\in(0,1]$ 為鬆弛參數）：
$$
\tilde{\mathcal U}_f=\Big\{\mathbf F_B:\ \frac{F_x^2}{c_x(F_z)^2}+\frac{F_y^2}{c_y(F_z)^2}\le s^2,\ \ F_z\ge0,\ \ \|\mathbf F_B\|\le N T_{\max}\Big\},
$$
$$
c_x(z)=g(n_x,\sigma_y,z)+g(n_y,\sigma_x,z),\qquad
c_y(z)=g(n_x,\sigma_x,z)+g(n_y,\sigma_y,z),
$$
$$
g(n_k,\sigma,z)=\begin{cases}n_kT_{\max},&\sigma\ge\pi/2\\[2pt]\dfrac{n_k}{N}\,|z|\tan\sigma,&\text{otherwise}\ (n_k\neq0)\end{cases},
$$
$n_x$、$n_y$ 為安裝角 $\psi_i=0$ 與 $\psi_i=\pi/2$ 的推力器數目。本機 $\psi_i=0$（$n_x=N$），簡化為
$$
\Big(\frac{F_x}{F_z\tan\sigma_y}\Big)^2+\Big(\frac{F_y}{F_z\tan\sigma_x}\Big)^2\le s^2,\qquad \|\mathbf F_B\|\le NT_{\max}.
$$
當 $\mathbf F_B$ 在此錐內時，平分 $\mathbf f_i=\mathbf F_B/N$ 必然可行，所以它是 AFS 的內近似。位置控制器的推力錐 $\|\mathbf F_{B,xy}\|\le\tan\bar\sigma\,F_z$（$\bar\sigma=\min(\sigma_x,\sigma_y)$）是它的圓錐內接版本。

### 1.7 可達力矩空間（AMS）與以力為條件的 AMS
**(a) 全域解析橢球**（描述機體大致的力矩能力，用於分析與作圖；正方形機架 $|x_i|=|y_i|=\ell_i$、$z_i=0$、$\psi_i=0$、推力下限 0）：
$$
\tilde{\mathcal U}_\tau=\big\{\boldsymbol\tau:\ \boldsymbol\tau^\top D\,\boldsymbol\tau\le1\big\},\qquad
D=\mathrm{diag}\big(d_x^{-2},d_y^{-2},d_z^{-2}\big),\qquad d_k=\frac{s}{\sqrt2}\,\bar\tau_k ,
$$
$$
\bar\tau_x=T_{\max}\sum_i[y_i]_+,\qquad
\bar\tau_y=T_{\max}\sum_i[-x_i]_+,\qquad
\bar\tau_z=T_{\max}\,\phi(\sigma_x,\sigma_y)\sum_i\ell_i ,
$$
$$
\phi(\sigma_x,\sigma_y)=\max_{|\eta_x|\le\sigma_x,\ |\eta_y|\le\sigma_y}\frac{|f_x|+|f_y|}{T}
=\max\big(\cos\eta_x\sin\eta_y+\sin\eta_x\big)=
\begin{cases}\sqrt{1+\sin^2\sigma_y},&\arctan\!\big(1/\sin\sigma_y\big)\le\sigma_x\\[2pt]\cos\sigma_x\sin\sigma_y+\sin\sigma_x,&\text{otherwise}\end{cases}
$$
$[\cdot]_+=\max(\cdot,0)$。$\phi$ 依 (1.3) 的推力器模型推導：對固定 $\eta_y$，最佳 $\eta_x$ 滿足 $\tan\eta_x^\star=1/\sin\eta_y$，此時值為 $\sqrt{1+\sin^2\eta_y}$，再取 $\eta_y=\sigma_y$。$s=1$ 時 $1/\sqrt2$ 的縮放經數值驗證為內接（$\sigma_x,\sigma_y\in[10^\circ,60^\circ]$），可嚴格證明的保守值為 $1/\sqrt3$。

**(b) 以力為條件的 AMS。** 聯合可達力旋量集合與以力為條件的 AMS 定義為
$$
\mathcal U_w=\{M\mathbf f:\ \mathbf f_i\in\mathcal U_{f,i}\},\qquad
\mathcal T(\mathbf F_B)=\{M_\tau\mathbf f:\ M_f\mathbf f=\mathbf F_B,\ \mathbf f_i\in\mathcal U_{f,i}\},\qquad
[\mathbf F_B;\boldsymbol\tau]\in\mathcal U_w\iff\boldsymbol\tau\in\mathcal T(\mathbf F_B).
$$
$\mathcal T(\mathbf F_B)$ 依賴完整的 $\mathbf F_B$（不只 $F_z$）；力與力矩各自可行不代表同時可行。(a) 的橢球只描述機體大致的力矩能力，不用於分配與證明。控制分配採力優先：先把力投影到 $\tilde{\mathcal U}_f$ 並精確達成，再以當下的力求出條件 AMS，沿期望力矩方向縮放。$\mathcal T(\mathbf F_B)$ 一般沒有解析形式；分配與證明使用的多面體內近似 $\mathcal T_A(\mathbf F_B)$ 需要偽逆 $M^\dagger$ 的力矩欄，於 3.3 給出。

---

### 1.8 機體與控制器參數

| 參數 | 符號 | 數值 |
|---|---|---|
| 質量 | $m$ | $2.0$ kg |
| 轉動慣量 | $J$ | $\mathrm{diag}(0.038,\ 0.042,\ 0.071)$ kg·m² |
| 力臂 | $l_x,\ l_y$ | $0.16$ m，$0.16$ m |
| 單顆最大推力 | $T_{\max}$ | $9$ N |
| 舵機行程 | $\sigma_x,\ \sigma_y$ | $\pm30^\circ$，$\pm30^\circ$ |
| 讓步角 | $\sigma_Y$ | $25^\circ$ |

註（暫定值，待確認）：$m$ 為空機重（含電源線約 2.2 kg；懸停時分配器總推力反推約 2.0 kg）；$J$ 為控制器使用之值（韌體 `calc_team_inertia`：`VEH_NAV_I*` 加上四個 0.1 kg 模組於 $(\pm0.16,\pm0.16)$ m 的平行軸項），由飛行 log 辨識約為 $\mathrm{diag}(0.029,0.038,0.066)$ kg·m²；$l_x,l_y$ 為 `CA_MDi_PX/PY`；舵機行程為分配器角度上限（`CA_SV_TLi_MINA/MAXA`，實測對應約 $\pm35^\circ$）；$\sigma_Y$ 為 `PFA_YIELD_TILT`。數值取自 2026-12-13 的飛行 log。


**控制器增益。** 實作採正規化形式 $\mathbf f_d=m(\cdots+K_p\mathbf e_p+K_v\mathbf e_v)$、$\boldsymbol\tau_B=-J(K_R\mathbf e_R+K_\omega\boldsymbol\omega)$；換算為力／力矩增益 $k_p=mK_p$、$k_v=mK_v$、$k_R=JK_R$、$k_\omega=JK_\omega$（逐軸，與 MorphQuad 相同單位），其中 $m=2.0$ kg、$J=\mathrm{diag}(0.038,0.042,0.071)$ kg·m²。

| 增益 | 符號 | 正規化值 | 換算值 |
|---|---|---|---|
| 位置增益 | $K_p\ /\ k_p$ | $(25,\ 25,\ 20)$ s⁻² | $(50,\ 50,\ 40)$ N/m |
| 速度增益 | $K_v\ /\ k_v$ | $(10,\ 10,\ 10)$ s⁻¹ | $(20,\ 20,\ 20)$ N·s/m |
| 姿態增益 | $K_R\ /\ k_R$ | $(50,\ 50,\ 50)$ s⁻² | $(1.90,\ 2.10,\ 3.55)$ N·m/rad |
| 角速度增益 | $K_\omega\ /\ k_\omega$ | $(15,\ 15,\ 8)$ s⁻¹ | $(0.57,\ 0.63,\ 0.57)$ N·m·s/rad |

各軸依序為 $(x,y,z)$ 或 (roll, pitch, yaw)；來源為 `PFA_GAIN_{X,Y,Z}_{P,D}` 與 `PFA_{ROLL,PITCH,YAW}_{P,D}`。正規化值對應每軸二階系統 $\omega_n=\sqrt{K_p}$、$\zeta=K_v/(2\sqrt{K_p})$：平移 $\omega_n\approx5$ rad/s、$\zeta\approx1$；roll/pitch $\omega_n\approx7.1$ rad/s、$\zeta\approx1.06$；yaw $\zeta\approx0.57$。

## 2 Control

### 2.1 位置控制器

#### 2.1.1 含前饋的 PD 控制律
$$
\mathbf e_p=\mathbf p_r-\mathbf p,\qquad
\mathbf e_v=\operatorname{sat}(\mathbf v_r)-\mathbf v,
$$
$$
\boxed{\ \mathbf f_d=m\big(\mathbf a_r+g\mathbf e_3+K_p\mathbf e_p+K_v\mathbf e_v\big)\ },\qquad
\boxed{\ \mathbf f_r=m\big(\mathbf a_r+g\mathbf e_3\big)\ },
$$
$\mathbf f_r$ 為名目力（重力補償 + 加速度前饋），$\mathbf f_d$ 為期望力。參考值在兩筆設定點之間以一階保持外插：$\mathbf p_r\leftarrow\mathbf p_r+\mathbf v_r\Delta+\tfrac12\mathbf a_r\Delta^2$、$\mathbf v_r\leftarrow\mathbf v_r+\mathbf a_r\Delta$，$\Delta\le\Delta_{\max}$。

#### 2.1.2 世界到機體座標的力轉換
$$
\mathbf b=\frac{1}{F_{\max}}R^\top\mathbf f_d ,
$$
使用量測姿態 $R$，使平移與姿態解耦。

#### 2.1.3 具優先序的推力飽和
**(a) 側向方框：**
$$
|b_x|,|b_y|\le\beta_{xy},\qquad b_{\min}\le b_z\le b_{\max}.
$$
**(b) 垂直優先：** 側向被裁切時，重新求 $b_z$ 使世界座標垂直力不變：
$$
b_z=\frac{\bar f_{d,z}-R_{31}b_x-R_{32}b_y}{R_{33}},\qquad \bar f_{d,z}=\frac{(\mathbf f_d)_z}{F_{\max}},\qquad (R_{33}>0.5).
$$
**(c) 升力下限：** 裁切時 $b_z\ge\rho_{\min}\,b_h$，$b_h=mg/F_{\max}$。
**(d) 推力錐：**
$$
\|\mathbf b_{xy}\|\le\tan\bar\sigma\;b_z ,
$$
超出時保持方向、等比例縮放後，再做一次 (b)、(c)。輸出
$$
\boxed{\ \mathbf F_B=F_{\max}\,\mathrm{Sat}\Big(\frac{1}{F_{\max}}R^\top\mathbf f_d\Big)=F_{\max}\mathbf b\ }
$$
其中 $\mathrm{Sat}$ 依序為 (a) 側向方框、(b) 垂直優先、(c) 升力下限、(d) 推力錐。

### 2.2 姿態控制器

#### 2.2.1 姿態角度約束調節器
令參考姿態 $R_r$ 的推力軸為 $\mathbf t_r=R_r\mathbf e_3$，夾角 $\angle(\mathbf a,\mathbf b)=\operatorname{atan2}(\|\mathbf a\times\hat{\mathbf b}\|,\ \mathbf a^\top\hat{\mathbf b})$。

**姿態退讓（可行性，只用名目力）：**
$$
\theta_1=\angle(\mathbf t_r,\mathbf f_r),\qquad
\varphi_1=\max(\theta_1-\sigma_Y,\ 0),\qquad
\mathbf t_1=\mathrm{Rot}\!\Big(\frac{\mathbf t_r\times\mathbf f_r}{\|\mathbf t_r\times\mathbf f_r\|},\ \varphi_1\Big)\mathbf t_r ,
$$
$\sigma_Y$ 為允許的姿態–名目力夾角（`PFA_YIELD_TILT`）。$\mathbf t_1$ 為落在以 $\mathbf f_r$ 為軸、半角 $\sigma_Y$ 錐面上的最小旋轉。

**飄移保護（用低通後的期望力）：**
$$
\dot{\bar{\mathbf f}}_d=\frac{1}{\tau_f}\big(\mathbf f_d-\bar{\mathbf f}_d\big),\qquad
\theta_2=\angle(\mathbf t_1,\bar{\mathbf f}_d),\qquad
\varphi_2^\star=\max\big(\theta_2-(\bar\sigma+\delta),\ 0\big),
$$
$$
\varphi_2\leftarrow
\begin{cases}\varphi_2^\star,&\varphi_2^\star\ge\varphi_2\\ \max(\varphi_2^\star,\ \varphi_2-\rho\,\Delta t),&\text{otherwise}\end{cases},
\qquad \varphi_2\le\theta_2,
$$
$$
\mathbf t_d=\mathrm{Rot}\!\Big(\frac{\mathbf t_1\times\bar{\mathbf f}_d}{\|\mathbf t_1\times\bar{\mathbf f}_d\|},\ \varphi_2\Big)\mathbf t_1,\qquad
\angle(\mathbf t_d,\mathbf e_3)\le\max\big(\theta_{\max},\ \angle(\mathbf t_1,\mathbf e_3)\big),
$$
其中 $\tau_f=0.3$ s、$\delta=15^\circ$、$\rho$ 為恢復速率（`PFA_YIELD_RATE`）、$\theta_{\max}$ 為最大傾角（`MPC_TILTMAX_AIR`，以二分法求解）。期望姿態 $R_d$ 保持參考 yaw $\psi_r$，由 $\mathbf t_d$ 反解 roll、pitch。

#### 2.2.2 SO(3) 上的幾何 PD 控制
**完整控制律（用於分析）：**
$$
\mathbf e_R=\tfrac12\big(R_d^\top R-R^\top R_d\big)^\vee,\qquad
\mathbf e_\omega=\boldsymbol\omega-R^\top R_d\,\boldsymbol\omega_d,
$$
$$
\boxed{\ \boldsymbol\tau_B=J\big(-k_R\mathbf e_R-K_\omega\mathbf e_\omega\big)+\boldsymbol\omega\times J\boldsymbol\omega-J\big([\boldsymbol\omega]_\times R^\top R_d\boldsymbol\omega_d-R^\top R_d\dot{\boldsymbol\omega}_d\big)\ },
$$
此為以慣量正規化的形式：$k_R>0$ 為純量（單位 s⁻²），$K_\omega$ 為對角正定矩陣（單位 s⁻¹，$\underline K_\omega,\bar K_\omega$ 為其最小、最大元素），與實作的增益 $K_R=k_RI$、$K_\omega$ 相同。其中 $[\boldsymbol\omega_d]_\times=R_d^\top\dot R_d$。$R_d$ 由參考姿態 $R_r$ 與名目力 $\mathbf f_r$ 經 2.2.1 決定，所以 $\boldsymbol\omega_d$、$\dot{\boldsymbol\omega}_d$ 可由參考軌跡的解析式（$R_r$、$\mathbf a_r$、$\dot{\mathbf a}_r$）或對 $R_d$ 數值微分求得。

**實作的簡化：** 飛行韌體使用
$$
\boldsymbol\tau_B^{\mathrm{imp}}=-J\big(K_R\mathbf e_R+K_\omega\boldsymbol\omega\big),
$$
其中 $K_R=k_RI$（$k_R=50$）、$K_\omega=\mathrm{diag}(15,15,8)$，與完整控制律的增益形式相同。差別為 (i) 未補償陀螺項 $\boldsymbol\omega\times J\boldsymbol\omega$；(ii) 未使用角速度與角加速度前饋，$\boldsymbol\omega_d=\dot{\boldsymbol\omega}_d=\mathbf 0$；(iii) 使用控制器估計的慣量 $J_{\rm ctrl}$（1.8），與實際慣量不同時 $J$ 無法完全相消；並以 $\tau_{\max}$ 正規化、限幅於 $[-1,1]$。以下的分析以完整控制律為標稱系統，再於 Corollary 1 將 (i)–(iii) 視為擾動。

### 2.3 穩定性分析

**誤差定義與閉迴路。** 令 $\mathbf e_p=\mathbf p_r-\mathbf p$、$\mathbf e_v=\mathbf v_r-\mathbf v$。若送出的力旋量等於命令（$R\mathbf F_B=\mathbf f_d$、$\boldsymbol\tau_B$ 如 2.2.2），代入 1.5 的動力學得
$$
\dot{\mathbf e}_p=\mathbf e_v,\qquad \dot{\mathbf e}_v=-K_p\mathbf e_p-K_v\mathbf e_v, \tag{E1}
$$
$$
\dot{\mathbf e}_R=\tfrac12\big(\operatorname{tr}(R^\top R_d)I-R^\top R_d\big)\mathbf e_\omega,\qquad
\dot{\mathbf e}_\omega=-k_R\mathbf e_R-K_\omega\mathbf e_\omega. \tag{E2}
$$
因為力以**量測姿態** $R$ 投影（2.1.2），平移誤差 (E1) 與姿態誤差 (E2) 完全解耦。

**Twist 追蹤誤差。** 以 1.5 的 twist $\boldsymbol\xi=[\mathbf v_B;\boldsymbol\omega]$ 表示時，期望 twist 轉到目前機體座標為 $\boldsymbol\xi_d=[R^\top\mathbf v_r;\ R^\top R_d\boldsymbol\omega_d]$，twist 追蹤誤差定義為
$$
\mathbf e_\xi=\boldsymbol\xi-\boldsymbol\xi_d=\begin{bmatrix}R^\top(\mathbf v-\mathbf v_r)\\ \boldsymbol\omega-R^\top R_d\boldsymbol\omega_d\end{bmatrix}=\begin{bmatrix}-R^\top\mathbf e_v\\ \mathbf e_\omega\end{bmatrix}\in\mathbb R^6 .
$$
角速度部分即 $\mathbf e_\omega$；平移部分為 $\mathbf e_v$ 轉到機體座標並反號（本文誤差採「參考減實際」，$\mathbf e_\xi$ 採「實際減期望」），故 $\|\mathbf e_\xi\|^2=\|\mathbf e_v\|^2+\|\mathbf e_\omega\|^2$，誤差動能為 $\tfrac12\mathbf e_\xi^\top\mathrm{diag}(mI_3,J)\,\mathbf e_\xi$；Theorem 1 以質量與慣量正規化，對應 $\tfrac12\|\mathbf e_\xi\|^2=\tfrac12\|\mathbf e_v\|^2+\tfrac12\|\mathbf e_\omega\|^2$，即 $\mathcal V$ 的動能部分。分析仍以世界座標的 $\mathbf e_v$ 進行，使平移誤差與姿態解耦。

**Assumption 1（參考訊號）：** $\mathbf p_r,\mathbf v_r,\mathbf a_r,\dot{\mathbf a}_r$ 有界；$R_d(t)$ 分段連續可微，$\|\boldsymbol\omega_d\|\le\bar\omega_d$、$\|\dot{\boldsymbol\omega}_d\|\le\bar{\dot\omega}_d$。

**Assumption 2（名目可行性）：** 參考軌跡的名目力滿足 $0<\underline f_r\le\|\mathbf f_r\|\le\bar f_r$，且姿態讓步角 $\sigma_Y<\bar\sigma$。

**Assumption 3（參數一致）：** 控制器、分配器使用相同的 $m$、$F_{\max}$、$J$ 與推力器模型，即分配器的力旋量映射與 1.4 相同。

**Proposition 1（精確分配的充分條件）：** 設力的分配目標 $\mathbf u_{f,d}$ 使 $\tfrac14\mathbf u_{f,d}\in\mathcal U^c_{f,i}$（$i=1,\dots,4$），且 $\mathbf u_{\tau,d}\in\mathcal T_A(\mathbf u_{f,d})$（3.3）。則 TWA 第一步 $d_1=1$，分配結果滿足 $M\mathbf f=\mathbf u_d$。特別地，若 $\mathbf u_{f,r}\in\tilde{\mathcal U}_f$ 使投影不作用，且 $\mathbf u_{\tau,r}\in\mathcal T_A(\mathbf u_{f,r})$，則 $M\mathbf f=\mathbf u_r$。

*Proof.* 無力矩基準 $\mathbf f_i^{(0)}=\tfrac14\mathbf u_{f,d}\in\mathcal U^c_{f,i}$，且 $M\mathbf f^{(0)}=[\mathbf u_{f,d};\mathbf 0]$。TWA 第一步方向為 $\mathbf f_c=M^\dagger[\mathbf 0;\mathbf u_{\tau,d}]$，第 $i$ 區塊為 $A_i\mathbf u_{\tau,d}$。因 $\mathbf u_{\tau,d}\in\mathcal T_A$，端點 $\tfrac14\mathbf u_{f,d}+A_i\mathbf u_{\tau,d}\in\mathcal U^c_{f,i}$；$\mathcal U^c_{f,i}$ 為凸集，故整段 $\tfrac14\mathbf u_{f,d}+tA_i\mathbf u_{\tau,d}$（$t\in[0,1]$）都在 $\mathcal U^c_{f,i}\subseteq\mathcal U_{f,i}$ 內，3.2 的射線步長 $t^\star\ge1$，於是 $d_1=1$、$c=1$，$M\mathbf f=M\mathbf f^{(0)}+[\mathbf 0;\mathbf u_{\tau,d}]=\mathbf u_d$。PTE 在 $c=1$ 時不執行；內傾最佳化加入的 $k\beta\hat{\mathbf n}_{\mathrm{in}}\in\mathcal N(M)$，不改變 $M\mathbf f$。$\square$

此為充分條件而非必要條件：$\mathbf u_{\tau,d}\notin\mathcal T_A$ 時，TWA 後續步與 PTE 仍可能利用零空間精確達成，但方向保持不代表演算法完備，故不作此保證。

**Lemma 1（可行集合）：** 定義 $\Delta\mathbf f=m(K_p\mathbf e_p+K_v\mathbf e_v)$、姿態誤差角 $\vartheta_R=\arccos\!\big(1-\Psi(R,R_d)\big)$，$\Psi(R,R_d)=\tfrac12\operatorname{tr}(I-R_d^\top R)$，以及
$$
\Omega=\Big\{(\mathbf e_p,\mathbf e_v,R,\mathbf e_\omega):\ \|\Delta\mathbf f\|\le\varepsilon_f,\ \ \vartheta_R\le\bar\vartheta_R,\ \ \|\boldsymbol\tau_B\|\le\underline\tau\Big\},
$$
其中 $0<\varepsilon_f<\underline f_r$、$\bar\vartheta_R,\underline\tau>0$，推力錐 $\bar\sigma<\min(\sigma_x,\sigma_y)$，且滿足
$$
\sigma_Y+\bar\vartheta_R+\arcsin\frac{\varepsilon_f}{\underline f_r}\le\bar\sigma,\qquad
(\bar f_r+\varepsilon_f)\sin\bar\sigma\le\beta_{xy}F_{\max},\qquad
\sigma_Y+\arcsin\frac{\varepsilon_f+\tau_f\sup\|\dot{\mathbf f}_r\|}{\underline f_r}<\bar\sigma+\delta,
$$
$$
(\underline f_r-\varepsilon_f)\cos\bar\sigma\ge NT_{\min},\qquad \bar f_r+\varepsilon_f\le NT_{\max},\qquad
\underline\tau\le\min_{\mathbf F\in\Phi}\underline\tau(\mathbf F),
$$
$\Phi=\{\mathbf F:\ \underline f_r-\varepsilon_f\le\|\mathbf F\|\le\bar f_r+\varepsilon_f,\ \angle(\mathbf F,\mathbf e_3)\le\bar\sigma\}$，$\underline\tau(\mathbf F)$ 為 3.3 中 $\mathcal T_A(\mathbf F)$ 的內接球半徑。另設低通狀態初值 $\|\bar{\mathbf f}_d(0)-\mathbf f_r(0)\|\le\varepsilon_f+\tau_f\sup\|\dot{\mathbf f}_r\|$，且飄移保護的讓步角初值 $\varphi_2(0)=0$。則在 $\Omega$ 內：(a) 方框、垂直優先與推力錐都不作用，$R\mathbf F_B=\mathbf f_d$；(b) 姿態約束調節器的第二階段不作用，$R_d$ 只由 $R_r$ 與 $\mathbf f_r$ 決定，與狀態無關；(c) $\tfrac14\mathbf F_B\in\mathcal U^c_{f,i}$ 且 $\boldsymbol\tau_B\in\mathcal T_A(\mathbf F_B)$，由 Proposition 1，$M\mathbf f=\mathbf u_r$。

*Proof sketch.* 第一階段保證 $\angle(R_d\mathbf e_3,\mathbf f_r)\le\sigma_Y$。機體推力軸與 $\mathbf f_d$ 的夾角滿足三角不等式
$\angle(R\mathbf e_3,\mathbf f_d)\le\angle(R\mathbf e_3,R_d\mathbf e_3)+\angle(R_d\mathbf e_3,\mathbf f_r)+\angle(\mathbf f_r,\mathbf f_d)\le\bar\vartheta_R+\sigma_Y+\arcsin(\varepsilon_f/\underline f_r)\le\bar\sigma$，故推力錐不作用；機體側向分量 $\le\|\mathbf f_d\|\sin\bar\sigma\le\beta_{xy}F_{\max}$，故方框不作用，也就不觸發垂直優先。低通後的 $\bar{\mathbf f}_d$ 與 $\mathbf f_r$ 的差不超過 $\varepsilon_f+\tau_f\sup\|\dot{\mathbf f}_r\|$，故 $\theta_2<\bar\sigma+\delta$；又 $\varphi_2(0)=0$，第二階段的讓步角維持為零。由 $\dot{\mathbf q}_f=(\Delta\mathbf f-\mathbf q_f)/\tau_f-\dot{\mathbf f}_r$（$\mathbf q_f=\bar{\mathbf f}_d-\mathbf f_r$）得 $\|\mathbf q_f(t)\|\le e^{-t/\tau_f}\|\mathbf q_f(0)\|+(1-e^{-t/\tau_f})(\varepsilon_f+\tau_f\sup\|\dot{\mathbf f}_r\|)$，在初值條件下此界對所有 $t$ 成立。對 (c)：$\mathbf F_B=R^\top\mathbf f_d$ 滿足 $\|\mathbf F_B\|\in[\underline f_r-\varepsilon_f,\bar f_r+\varepsilon_f]$、與機體 $z$ 軸夾角 $\le\bar\sigma<\min(\sigma_x,\sigma_y)$，故 $\mathbf F_B\in\Phi$；夾角條件給出 $|F_x|\le F_z\tan\sigma_y$、$|F_y|\le F_z\tan\sigma_x$，推力條件給出 $F_z/4\ge T_{\min}$、$\|\mathbf F_B\|/4\le T_{\max}$，即 $\tfrac14\mathbf F_B\in\mathcal U^c_{f,i}$；$\|\boldsymbol\tau_B\|\le\underline\tau\le\underline\tau(\mathbf F_B)$ 給出 $\boldsymbol\tau_B\in\mathcal T_A(\mathbf F_B)$。$\square$

**Theorem 1（指數穩定）：** 在 Assumptions 1–3 下，考慮完整控制律（2.1.1、2.2.2）與第 3 章的控制分配。選擇
$$
0<c_1<\min\Big\{\sqrt{\underline k_p},\ \frac{4\underline k_p\underline k_v}{4\underline k_p+\bar k_v^2}\Big\},\qquad
0<c_2<\min\Big\{\sqrt{k_R},\ \frac{4k_R\underline K_\omega}{4k_R+\bar K_\omega^2}\Big\},
$$
（$\underline k_p,\underline k_v,\bar k_v$ 為 $K_p,K_v$ 對角元素的最小、最大值），並令
$$
\mathcal V=\underbrace{\tfrac12\mathbf e_p^\top K_p\mathbf e_p+\tfrac12\|\mathbf e_v\|^2+c_1\mathbf e_p^\top\mathbf e_v}_{\mathcal V_1}
+\underbrace{\tfrac12\|\mathbf e_\omega\|^2+k_R\Psi(R,R_d)+c_2\mathbf e_R^\top\mathbf e_\omega}_{\mathcal V_2}.
$$
若 $\mathcal L_\nu=\{\mathcal V\le\nu\}\subset\Omega$，且初始條件滿足
$$
\Psi\big(R(0),R_d(0)\big)<\psi_2<2,\qquad \|\mathbf e_\omega(0)\|^2<2k_R\big(\psi_2-\Psi(R(0),R_d(0))\big),
$$
則 $\mathcal L_\nu$ 為正不變集合，且誤差的零平衡點 $(\mathbf e_p,\mathbf e_v,\mathbf e_R,\mathbf e_\omega)=\mathbf 0$ 為指數穩定，吸引域包含 $\mathcal L_\nu$。

*Proof.* 由 Lemma 1，在 $\Omega$ 內所有飽和與第二階段都不作用，閉迴路為 (E1)–(E2)。令 $\mathbf z_1=[\|\mathbf e_p\|,\|\mathbf e_v\|]^\top$、$\mathbf z_2=[\|\mathbf e_R\|,\|\mathbf e_\omega\|]^\top$。

平移部分：
$$
\dot{\mathcal V}_1=-\mathbf e_v^\top(K_v-c_1I)\mathbf e_v-c_1\mathbf e_p^\top K_p\mathbf e_p-c_1\mathbf e_p^\top K_v\mathbf e_v\le-\mathbf z_1^\top W_1\mathbf z_1,
\quad
W_1=\begin{bmatrix}c_1\underline k_p&-\tfrac{c_1\bar k_v}{2}\\-\tfrac{c_1\bar k_v}{2}&\underline k_v-c_1\end{bmatrix},
$$
且 $\mathbf z_1^\top M_{11}\mathbf z_1\le\mathcal V_1\le\mathbf z_1^\top M_{12}\mathbf z_1$，
$M_{11}=\tfrac12\begin{bmatrix}\underline k_p&-c_1\\-c_1&1\end{bmatrix}$、$M_{12}=\tfrac12\begin{bmatrix}\bar k_p&c_1\\c_1&1\end{bmatrix}$。

姿態部分（Lee et al. 2010, Proposition 1 的正規化形式）：由 $\dot\Psi=\mathbf e_R^\top\mathbf e_\omega$、$\dot{\mathbf e}_R=E\mathbf e_\omega$（$\|E\|\le1$）與 (E2)，
$$
\dot{\mathcal V}_2=-\mathbf e_\omega^\top K_\omega\mathbf e_\omega+c_2\mathbf e_\omega^\top E^\top\mathbf e_\omega-c_2k_R\|\mathbf e_R\|^2-c_2\mathbf e_R^\top K_\omega\mathbf e_\omega ;
$$
又 $\|\mathbf e_R\|^2=\Psi(2-\Psi)$，故在 $\Psi\le\psi_2<2$ 時 $\tfrac12\|\mathbf e_R\|^2\le\Psi\le\|\mathbf e_R\|^2/(2-\psi_2)$，得
$$
\mathbf z_2^\top M_{21}\mathbf z_2\le\mathcal V_2\le\mathbf z_2^\top M_{22}\mathbf z_2,\qquad \dot{\mathcal V}_2\le-\mathbf z_2^\top W_2\mathbf z_2,
$$
$$
M_{21}=\tfrac12\begin{bmatrix}k_R&-c_2\\-c_2&1\end{bmatrix},\quad
M_{22}=\tfrac12\begin{bmatrix}\tfrac{2k_R}{2-\psi_2}&c_2\\c_2&1\end{bmatrix},\quad
W_2=\begin{bmatrix}c_2k_R&-\tfrac{c_2\bar K_\omega}{2}\\-\tfrac{c_2\bar K_\omega}{2}&\underline K_\omega-c_2\end{bmatrix}.
$$
上述 $c_1,c_2$ 使 $M_{11},M_{12},M_{21},M_{22},W_1,W_2$ 皆正定。令 $\mathbf z=[\mathbf z_1;\mathbf z_2]$，則
$$
\underline\mu\|\mathbf z\|^2\le\mathcal V\le\bar\mu\|\mathbf z\|^2,\qquad \dot{\mathcal V}\le-\lambda_W\|\mathbf z\|^2,
$$
$\underline\mu,\bar\mu$ 為 $M_{11},M_{21}$ 的最小、$M_{12},M_{22}$ 的最大特徵值，$\lambda_W=\min(\lambda_{\min}(W_1),\lambda_{\min}(W_2))$。因 $\dot{\mathcal V}<0$，$\mathcal L_\nu$ 正不變，軌跡不離開 $\Omega$，Lemma 1 持續成立，故
$$
\|\mathbf z(t)\|\le\sqrt{\bar\mu/\underline\mu}\;\|\mathbf z(0)\|\;e^{-\frac{\lambda_W}{2\bar\mu}t}. \qquad\square
$$

**Corollary 1（實作控制律下的穩健性）：** 實作控制律可寫成 $\boldsymbol\tau_B^{\mathrm{imp}}=\boldsymbol\tau_B-\boldsymbol\Delta$，其中
$$
\boldsymbol\Delta=\underbrace{\boldsymbol\omega\times J\boldsymbol\omega}_{\Delta_1}
\ \underbrace{-\,J\big([\boldsymbol\omega]_\times R^\top R_d\boldsymbol\omega_d-R^\top R_d\dot{\boldsymbol\omega}_d\big)}_{\Delta_2}
\ \underbrace{+\,JK_\omega R^\top R_d\boldsymbol\omega_d}_{\Delta_3}
\ \underbrace{+\,(J_{\rm ctrl}-J)\big(k_R\mathbf e_R+K_\omega\boldsymbol\omega\big)}_{\Delta_4},
$$
其中 $\Delta_4$ 為控制器慣量誤差。閉迴路變為 $\dot{\mathbf e}_\omega=-k_R\mathbf e_R-K_\omega\mathbf e_\omega-J^{-1}\boldsymbol\Delta$。由 $\|\Delta_1\|\le\lambda_{\max}(J)\|\boldsymbol\omega\|^2$，存在 $\gamma_1,\gamma_\ell,\gamma_0\ge0$ 使
$$
\|J^{-1}\boldsymbol\Delta\|\le\gamma_1\|\mathbf z\|^2+\gamma_\ell\|\mathbf z\|+\gamma_0,\qquad \gamma_\ell=O\big(\|J^{-1}(J_{\rm ctrl}-J)\|(k_R+\bar K_\omega)\big),\quad \gamma_0=O(\bar\omega_d+\bar{\dot\omega}_d).
$$
令 $\kappa$ 滿足 $\|\partial\mathcal V_2/\partial\mathbf e_\omega\|\le\kappa\|\mathbf z\|$，則
$$
\dot{\mathcal V}\le-(\lambda_W-\kappa\gamma_\ell)\|\mathbf z\|^2+\kappa\gamma_1\|\mathbf z\|^3+\kappa\gamma_0\|\mathbf z\|,
$$
需 $\kappa\gamma_\ell<\lambda_W$（慣量誤差夠小）；以下記 $\lambda_W'=\lambda_W-\kappa\gamma_\ell$。
(a) **$R_d$ 為常數（$\gamma_0=0$）：** 在 $\|\mathbf z\|<\lambda_W'/(\kappa\gamma_1)$ 且 $\mathcal L_\nu\subset\Omega$ 的範圍內，零平衡點仍為局部指數穩定；陀螺項與慣量誤差只縮小吸引域。
(b) **$R_d$ 隨時間變化（$\gamma_0>0$）：** 若 $\gamma_0$ 夠小，使下式的界落在吸引域與 $\Omega$ 內，則誤差一致最終有界：
$$
\limsup_{t\to\infty}\|\mathbf z(t)\|\le\sqrt{\frac{\bar\mu}{\underline\mu}}\ \frac{\kappa\gamma_0}{\vartheta\,\lambda_W'},\qquad\vartheta\in(0,1).
$$
（Khalil, *Nonlinear Systems*, Lemma 9.1–9.2 與 Theorem 4.18。）

**Remark 1（增益形式）：** Theorem 1 採以慣量正規化的形式，直接對應實作增益 $K_R=50I$、$K_\omega=\mathrm{diag}(15,15,8)$：$J$ 在閉迴路中相消，$K_\omega$ 可各軸不同，但 $\Psi$ 的論證要求 $K_R=k_RI$ 為純量。若改寫為力矩增益 $k_R^{\rm phys}=JK_R=\mathrm{diag}(1.90,2.10,3.55)$ N·m/rad（1.8），則為非純量，不能套用以 $\tfrac12\mathbf e_\omega^\top J\mathbf e_\omega+k_R\Psi$ 為 Lyapunov 函數的物理純量形式。若 $K_R$ 也需各軸不同，可改用加權誤差函數 $\Psi_G=\tfrac12\operatorname{tr}\big(G(I-R_d^\top R)\big)$ 或在原點線性化（各軸為正增益的二階系統）得局部指數穩定。控制器慣量 $J_{\rm ctrl}$ 與實際慣量的差異（log 辨識約 $\mathrm{diag}(0.029,0.038,0.066)$ kg·m²）由 Corollary 1 的 $\Delta_4$ 處理。

**Remark 2（擾動的實測大小）：** 以實機 log（cone 30°、rpf 30°）與控制器慣量 $J_{\rm ctrl}=\mathrm{diag}(0.038,\,0.042,\,0.071)\ \mathrm{kg\,m^2}$ 計算，$\|\Delta_1\|$ 的 99 百分位約 $0.003$ Nm、最大 $0.016$ Nm，小於力矩命令（99 百分位 $0.36$–$0.99$ Nm）的 2%。$\Delta_2$ 估計約 $10^{-2}$ Nm 量級。$\Delta_3=JK_\omega R^\top R_d\boldsymbol\omega_d$ 在追蹤快速姿態參考時估計可達 $0.2$ Nm 量級，是姿態追蹤落後的主要來源；實驗中以軌跡規劃的每軸 lead 補償。$\Delta_4$ 依 log 辨識的慣量（約 $\mathrm{diag}(0.029,0.038,0.066)$）估計，roll 軸相對誤差約 30%。

**Remark 3（飽和時的行為）：** $\Omega$ 之外，具優先序的推力飽和會作用，Theorem 1 不保證指數收斂。但 (i) 垂直優先使世界座標垂直力維持命令值，高度誤差動態不受側向裁切影響；(ii) 第二階段的觸發角 $\theta_2$ 隨位置誤差單調增加，位置漂移因此有界。實驗中 rpf 30° 的最大位置誤差為 7 cm。在簡化模型下，飽和時的位置收斂可由 Proposition 2 證明。

**Remark 4（吸引域的數值估計）：** 代入 1.8 的參數：$m=2.0$ kg、$|\mathbf a_r|\le0.5$ m/s²（$\underline f_r=18.6$ N、$\bar f_r=20.6$ N）、$\|\dot{\mathbf f}_r\|\le2.5$ N/s、$K_p=\mathrm{diag}(25,25,20)$、$K_v=\mathrm{diag}(10,10,10)$、$K_R=50I$、$K_\omega=\mathrm{diag}(15,15,8)$、$J=\mathrm{diag}(0.038,0.042,0.071)$、舵機行程 $\sigma_x=\sigma_y=30^\circ$、$T\in[1.17,9.015]$ N、$\beta_{xy}F_{\max}=10.8$ N、$\delta=15^\circ$、$\tau_f=0.3$ s。姿態部分採正規化 Lyapunov 函數 $\mathcal V_2=k_R\Psi+\tfrac12\|\mathbf e_\omega\|^2+c_2\mathbf e_R^\top\mathbf e_\omega$（實作力矩 $-J(K_R\mathbf e_R+K_\omega\boldsymbol\omega)$ 中 $J$ 相消，$k_R=50$），條件 $c_2<\min\{\sqrt{k_R},\ 4k_R\underline K_\omega/(4k_R+\bar K_\omega^2)\}=3.76$；平移部分 $c_1<\min\{\sqrt{\underline k_p},4\underline k_p\underline k_v/(4\underline k_p+\bar k_v^2)\}=4.44$。取 $c_1=2.22$、$c_2=0.75$。

計算步驟：(i) 角度餘裕 $\bar\sigma-\sigma_Y$ 先平均分給 $\bar\vartheta_R$ 與 $\arcsin(\varepsilon_f/\underline f_r)$，$\varepsilon_f$ 另受方框條件 $(\bar f_r+\varepsilon_f)\sin\bar\sigma\le\beta_{xy}F_{\max}$ 限制；(ii) $\underline\tau=\min_{\mathbf F\in\Phi}\underline\tau(\mathbf F)$ 由 3.3 的 $\mathcal T_A$ 計算（最差情況出現在推力相對機體傾斜 $\bar\sigma$ 時）；(iii) 姿態子水平集合內的力矩上界 $\max_kJ_{kk}(K_R\sin\bar\vartheta_R+K_{\omega,k}\|\mathbf e_\omega\|_{\max})$ 若超過 $\underline\tau$，就縮小 $\bar\vartheta_R$；(iv) 平移吸引域 $\{\mathcal V_1\le\nu_1\}$，$\nu_1=\varepsilon_f^2/\big(2\lambda_{\max}(H_fP_p^{-1}H_f^\top)\big)$，$P_p=\begin{bmatrix}K_p&c_1I\\c_1I&I\end{bmatrix}$、$H_f=m[K_p\ K_v]$。所有列皆滿足 Lemma 1 的推力上下限與第二階段不觸發條件。

| $\bar\sigma$ | $\sigma_Y$ | $\bar\vartheta_R$ | $\varepsilon_f$ (N) | $\underline\tau$ (N·m) | $\lVert\mathbf e_\omega\rVert_{\max}$ | 吸引域：$\lvert e_{p,i}\rvert$（$\mathbf e_v=0$） | 吸引域：$\lVert\mathbf e_v\rVert$（$\mathbf e_p=0$） |
|---|---|---|---|---|---|---|---|
| 25° | 0° | 1.69° | 4.93 | 0.23 | 0.21 rad/s | 4.9 / 4.9 / 5.5 cm | 0.25 m/s |
| 25° | 10° | 1.72° | 4.28 | 0.24 | 0.21 rad/s | 4.3 / 4.3 / 4.8 cm | 0.21 m/s |
| 25° | 15° | 1.94° | 2.61 | 0.27 | 0.24 rad/s | 2.6 / 2.6 / 2.9 cm | 0.13 m/s |
| 25° | 20° | 2.25° | 0.89 | 0.30 | 0.28 rad/s | 0.9 / 0.9 / 1 cm | 0.045 m/s |
| 28° | 0° | 0.81° | 2.38 | 0.11 | 0.10 rad/s | 2.4 / 2.4 / 2.7 cm | 0.12 m/s |
| 28° | 15° | 0.79° | 2.38 | 0.11 | 0.10 rad/s | 2.4 / 2.4 / 2.7 cm | 0.12 m/s |
| 28° | 20° | 0.82° | 2.33 | 0.11 | 0.10 rad/s | 2.3 / 2.3 / 2.6 cm | 0.12 m/s |
| 28° | 25° | 0.89° | 0.69 | 0.12 | 0.11 rad/s | 0.7 / 0.7 / 0.8 cm | 0.034 m/s |

（$\bar\sigma$ 為位置控制器推力錐，必須嚴格小於舵機行程 $30^\circ$；$\bar\sigma=30^\circ$ 時 $\underline\tau=0$，Lemma 1 不成立。$\sigma_Y$ 必須小於 $\bar\sigma$。）

三點觀察：(i) 吸引域主要受 $\underline\tau$ 限制：Lemma 1 要求在所有 $\mathbf F\in\Phi$（含推力傾斜到 $\bar\sigma$）下都保有力矩，而 $\mathcal T_A$ 在推力傾斜時偏保守，使 $\underline\tau$ 只有 0.1–0.3 N·m，姿態區域因此只有約 1–2°、0.1–0.3 rad/s；$\bar\sigma$ 越接近舵機行程，$\underline\tau$ 越小（28° 時約為 25° 時的一半）。(ii) $\sigma_Y\to\bar\sigma$ 時 $\varepsilon_f\to0$，平移吸引域縮小到零，因此 $\sigma_Y$ 必須小於 $\bar\sigma$ 並保留餘裕。(iii) 此估計基於最壞情況的角度三角不等式、固定分配內近似 $\mathcal T_A$ 與 Lyapunov 子水平集合，相當保守；實驗中的追蹤誤差（數公分、數度）已超出估計，但仍收斂。若以利用零空間的精確條件 AMS（數值求得）取代 $\mathcal T_A$，$\underline\tau$ 與吸引域可明顯放大。


#### 2.3.1 串聯結構：姿態先收斂，位置再收斂
Theorem 1 為了讓位置在整個過程中完全不飽和，把姿態誤差也限制在 $\bar\vartheta_R$（數度）內，這相當保守。實際上姿態只由力矩控制，**姿態誤差動態不受推力飽和影響**；推力飽和只透過力誤差影響平移。以下用串聯（cascade）結構放寬姿態的吸引域。

令平移的力誤差為 $\boldsymbol\gamma=R\mathbf F_B-\mathbf f_d$（飽和時 $\boldsymbol\gamma\ne\mathbf 0$），則平移誤差動態為
$$
\dot{\mathbf e}_p=\mathbf e_v,\qquad m\dot{\mathbf e}_v=-m(K_p\mathbf e_p+K_v\mathbf e_v)-\boldsymbol\gamma. \tag{E3}
$$

**Assumption 4（力矩可行）：** 沿著閉迴路軌跡 $\boldsymbol\tau_B\in\mathcal T_A(\mathbf F_B)$（3.3，由 Proposition 1 力矩精確達成），且姿態約束調節器的第二階段不作用（$R_d$ 只由 $R_r$、$\mathbf f_r$ 決定）。

**Theorem 2（串聯穩定）：** 在 Assumptions 1–4 下，若姿態初始條件滿足 Lee 的條件
$$
\Psi\big(R(0),R_d(0)\big)<\psi_2<2,\qquad \|\mathbf e_\omega(0)\|^2<2k_R\big(\psi_2-\Psi(R(0),R_d(0))\big),
$$
則：(a) 姿態誤差與飽和無關，$(\mathbf e_R,\mathbf e_\omega)\to\mathbf 0$ 指數收斂；(b) 存在有限時間 $T^\star$，使 $t\ge T^\star$ 時 $\vartheta_R(t)\le\bar\vartheta_R$；(c) 若平移誤差在 $T^\star$ 時落在 Theorem 1 的平移吸引域 $\{\mathcal V_1\le\nu_1\}$ 內，則此後不再飽和，所有誤差指數收斂到零。

*Proof sketch.* (a) 姿態誤差動態 (E2) 不含 $\boldsymbol\gamma$，由 Assumption 4 力矩精確送出，Lee 的結果直接成立。(b) 由 Theorem 1 的姿態部分，$\dot{\mathcal V}_2\le-\beta_R\mathcal V_2$，$\beta_R=\lambda_{\min}(W_2)/\lambda_{\max}(M_{22})$，故 $\mathcal V_2(t)\le\mathcal V_2(0)e^{-\beta_Rt}$。又 $\|\mathbf e_R\|^2=\Psi(2-\Psi)\le2\Psi$，對 $\|\mathbf e_\omega\|$ 取最小值得
$$
\mathcal V_2\ge\tfrac12\|\mathbf e_\omega\|^2+k_R\Psi-c_2\sqrt{2\Psi}\,\|\mathbf e_\omega\|\ge(k_R-c_2^2)\Psi ,
$$
（$c_2<\sqrt{k_R}$ 使係數為正），所以 $\Psi(t)\le\mathcal V_2(0)e^{-\beta_Rt}/(k_R-c_2^2)$。$\vartheta_R\le\bar\vartheta_R$ 等價於 $\Psi\le1-\cos\bar\vartheta_R$，取
$$
T^\star=\max\Big\{0,\ \frac1{\beta_R}\ln\frac{\mathcal V_2(0)}{(k_R-c_2^2)(1-\cos\bar\vartheta_R)}\Big\}.
$$
此界含初始角速度：只用 $\Psi(0)$ 的界不成立（例如 $\Psi(0)=0$、$\mathbf e_\omega(0)\ne\mathbf 0$ 時姿態誤差仍會先增大）。(c) $[0,T^\star]$ 期間，由 (E3) 與 $\boldsymbol\gamma=R\mathbf u_{f,d}-\mathbf f_d$，$m\dot{\mathbf e}_v=m(\mathbf a_r+g\mathbf e_3)-R\mathbf u_{f,d}$，而 3.3 的投影使 $\|\mathbf u_{f,d}\|\le NT_{\max}$，故
$$
\|\dot{\mathbf e}_v\|\le\bar a,\qquad \bar a=\sup\|\mathbf a_r\|+g+NT_{\max}/m ,
$$
$$
\|\mathbf e_v(T^\star)\|\le\|\mathbf e_v(0)\|+\bar aT^\star,\qquad
\|\mathbf e_p(T^\star)\|\le\|\mathbf e_p(0)\|+\|\mathbf e_v(0)\|T^\star+\tfrac12\bar aT^{\star2},
$$
平移誤差在 $T^\star$ 時有明確的上界（$\boldsymbol\gamma$ 本身隨誤差線性增長，不能直接當成有界輸入）；$t\ge T^\star$ 時姿態已在 $\bar\vartheta_R$ 內，平移若在 $\{\mathcal V_1\le\nu_1\}$ 內，由 Lemma 1 不再飽和，$\boldsymbol\gamma=\mathbf 0$，回到 Theorem 1。$\square$

例如參考姿態從 $-30^\circ$ 轉到 $30^\circ$（初始姿態誤差 $60^\circ$），只要兩者都在 $\sigma_Y$ 內，姿態一定收斂；轉動過程中位置可能暫時偏移，姿態收斂後再收斂回來。

#### 2.3.2 飽和時的位置收斂
**Proposition 2（飽和 PD 的全域漸近收斂）：** 考慮簡化模型：姿態已收斂到 $R_d$ 且固定、參考為定點（$\mathbf a_r=\mathbf 0$）、增益為純量 $K_p=k_pI$、$K_v=k_vI$，並設可行的回饋力集合包含以名目力為中心、半徑 $\rho>0$ 的球，$R_d$ 與名目力夾角不超過 $\sigma_Y$ 時，可取
$$
\rho=\min\big\{\underline f_r\sin(\bar\sigma-\sigma_Y),\ \beta_{xy}F_{\max}-\bar f_r\sin\sigma_Y,\ NT_{\max}-\bar f_r,\ \underline f_r\cos\sigma_Y-F_{z,\min}\big\},
$$
四項依序來自推力錐、側向方框、總推力上限與垂直下限（$F_{z,\min}=\max(b_{\min}F_{\max},NT_{\min})$），以 1.8 的參數第一項最小，飽和以方向保持的投影 $\operatorname{sat}_\rho(\mathbf u)=\mathbf u\min(1,\rho/\|\mathbf u\|)$ 表示：
$$
\ddot{\mathbf e}_p=-\frac1m\operatorname{sat}_\rho\!\big(m(k_p\mathbf e_p+k_v\dot{\mathbf e}_p)\big).
$$
則 $(\mathbf e_p,\dot{\mathbf e}_p)=\mathbf 0$ **全域漸近穩定**，並在進入 Theorem 1 的吸引域後指數收斂。

*Proof.* 令 $\mathbf y=k_p\mathbf e_p+k_v\dot{\mathbf e}_p$、$\sigma(\mathbf y)=\tfrac1m\operatorname{sat}_\rho(m\mathbf y)$，$\Phi(\mathbf y)=\int_0^{\|\mathbf y\|}\|\sigma(s\hat{\mathbf y})\|\,ds$（徑向，$\nabla\Phi=\sigma(\mathbf y)$），取
$$
\mathcal W=\Phi(\mathbf y)+\tfrac{k_p}{2}\|\dot{\mathbf e}_p\|^2 .
$$
則 $\dot{\mathcal W}=\sigma^\top(k_p\dot{\mathbf e}_p+k_v\ddot{\mathbf e}_p)+k_p\dot{\mathbf e}_p^\top\ddot{\mathbf e}_p=\sigma^\top k_p\dot{\mathbf e}_p-k_v\|\sigma\|^2-k_p\dot{\mathbf e}_p^\top\sigma=-k_v\|\sigma(\mathbf y)\|^2\le0$。$\mathcal W$ 徑向無界（$\Phi$ 隨 $\|\mathbf y\|$ 線性增長）。$\dot{\mathcal W}\equiv0$ 意味 $\mathbf y\equiv\mathbf 0$，則 $\ddot{\mathbf e}_p=\mathbf 0$、$\dot{\mathbf y}=k_p\dot{\mathbf e}_p=\mathbf 0$，故 $\dot{\mathbf e}_p=\mathbf 0$、$\mathbf e_p=\mathbf 0$。由 LaSalle 不變原理得全域漸近穩定。$\square$

**Remark 5：** 飽和期間誤差以接近定加速度 $\rho/m$ 被拉回（近似線性下降），進入吸引域後才呈指數收斂，所以整體是「全域漸近 + 局部指數」。Proposition 2 未包含第二階段：位置誤差夠大時第二階段會讓姿態傾向回饋力，增加該方向的側向能力，直觀上有利於收斂，但未證明。對角增益時（各軸增益不同），方向保持的投影會耦合各軸，此證明不直接適用；改用各軸獨立的方框飽和時，同樣的 Lyapunov 函數可逐軸套用。

#### 2.3.3 參考姿態不可行時
**Corollary 2（不可行參考）：** 設 $\sigma_Y$ 小於實際可行的傾角（$\sigma_Y<\bar\sigma$，$\bar\sigma$ 取舵機實際行程）。若參考姿態的推力軸與名目力的夾角 $\theta_1>\sigma_Y$（參考不可行），則第一階段令 $R_d\ne R_r$ 且 $\angle(R_d\mathbf e_3,\mathbf f_r)=\sigma_Y$，Theorems 1–2 對 $R_d$ 成立：
$$
\mathbf e_R\to\mathbf 0\ (\text{相對 }R_d),\qquad \mathbf e_p,\mathbf e_v\to\mathbf 0,\qquad
\vartheta(R_d,R_r)\to\max(\theta_1-\sigma_Y,\ 0)\ \ (\text{相對參考的殘差}).
$$
例如懸停時參考 roll $40^\circ$、$\sigma_Y=30^\circ$：姿態收斂到 $30^\circ$，位置照常收斂，相對參考有 $10^\circ$ 的殘差。若 $\sigma_Y$ 超過實際可行的傾角，Lemma 1 不成立，$R_d$ 本身不可行，系統會反覆飽和（漂移有界但不收斂），此情況不在保證範圍內。

#### 2.3.4 姿態約束調節器保證位置有界
以下在平面、準靜態的簡化模型下，證明姿態約束調節器（姿態退讓與飄移保護）保證位置有界，並說明沒有它時位置會發散。

**Assumption 5（平面準靜態模型）：** (i) 只考慮 roll 平面，參考為定點（$\mathbf a_r=\mathbf 0$），垂直優先使世界座標垂直力維持 $mg$；(ii) 姿態追蹤理想，$R=R_d$（姿態迴路遠快於平移，Theorem 2(a)）；(iii) 飄移保護不經低通、收回不限速（$\tau_f\to0$、$\rho\to\infty$）；(iv) 舵機實際可偏轉 $\sigma_s$（可能小於 $\sigma_Y$，即參考可能不可行），且 $\bar\sigma+\delta<\pi/2$、$\theta_{\max}+\sigma_s<\pi/2$。

令 $e=p_r-p$、回饋需求 $y=k_pe+k_v\dot e$、期望力方向 $\psi_F=\arctan(y/g)$。在 Assumption 5 下，期望姿態只由 $y$ 決定：
$$
\phi_1=\operatorname{sat}_{\sigma_Y}(\phi_r),\qquad
\phi(y)=\begin{cases}\phi_1,&|\phi_1-\psi_F|\le\bar\sigma+\delta\\[2pt]\operatorname{sat}_{\theta_{\max}}\big(\psi_F-\operatorname{sgn}(\psi_F-\phi_1)(\bar\sigma+\delta)\big),&\text{otherwise}\end{cases}
$$
實際推力角受舵機行程限制：
$$
\theta_T(y)=\operatorname{clamp}\big(\psi_F,\ \phi(y)-\sigma_s,\ \phi(y)+\sigma_s\big),
$$
因此平移誤差動態為
$$
\ddot e=-h(y),\qquad h(y)=g\tan\theta_T(y). \tag{E4}
$$
姿態退讓、飄移保護與推力飽和的效果全部包含在 $h(\cdot)$ 中。

**Proposition 3（有界性）：** 在 Assumption 5 下，若 $h$ 有界，且存在 $y_0\ge0$ 與 $h_0>0$ 使
$$
y\,h(y)>0\quad\text{且}\quad|h(y)|\ge h_0,\qquad\forall\,|y|>y_0, \tag{S}
$$
則 (E4) 的所有軌跡有界，並收斂到平衡點集合 $\{(y^\star/k_p,\,0):h(y^\star)=0\}$；若 $h$ 的零點唯一，即收斂到單一平衡點。

*Proof.* 取
$$
\mathcal W(e,\dot e)=\int_0^{y}h(s)\,ds+\frac{k_p}{2}\dot e^2,\qquad y=k_pe+k_v\dot e .
$$
由 (S)，$|y|>y_0$ 時 $\int_0^y h$ 至少以 $h_0(|y|-y_0)$ 增長；$|y|\le y_0$ 時因 $h$ 有界而有界。所以 $\mathcal W$ 下有界且對 $(e,\dot e)$ 徑向無界。沿 (E4)：
$$
\dot{\mathcal W}=h(y)\big(k_p\dot e+k_v\ddot e\big)+k_p\dot e\ddot e
=k_ph\dot e-k_vh^2-k_p\dot e h=-k_v\,h(y)^2\le0 .
$$
故 $\mathcal W(t)\le\mathcal W(0)$，軌跡有界。由 LaSalle 不變原理，軌跡收斂到 $\{h(y)\equiv0\}$ 中的最大不變集合；在其中 $\ddot e=0$，且 $\dot y=k_p\dot e+k_v\ddot e=k_p\dot e$ 必須使 $h(y)$ 維持為零，故 $\dot e=0$（否則 $y$ 會離開有界的零點集合），即 $e=y^\star/k_p$。$\square$

**Corollary 3（三種情況）：** 在 Assumption 5 下：

(a) **有姿態退讓，且 $\sigma_Y<\sigma_s$（參考可行或被讓步到可行）：** $|\phi_1|<\sigma_s$，所以 $0$ 位於 $[\phi-\sigma_s,\phi+\sigma_s]$ 內部，$\theta_T$ 與 $\psi_F$ 同號，$h$ 的零點只有 $y=0$，且 $y\,h(y)>0$ 對所有 $y\ne0$ 成立（飄移保護作用時，$\phi$ 只會往 $\psi_F$ 移動，不改變此結論）。由 Proposition 3，位置收斂到零（與 Proposition 2 一致）。若 $\sigma_Y=\sigma_s$，$h$ 在一側可能有一段零點，位置可能停在非零的偏移，因此 $\sigma_Y$ 應嚴格小於 $\sigma_s$。

(b) **只有飄移保護，$\sigma_Y>\sigma_s$（讓步角設得比舵機能力大）：** 小的 $|y|$ 時 $\phi=\phi_1$，推力角 $\theta_T=\phi_1-\sigma_s>0$ 方向錯誤；但 $|y|$ 夠大時第二階段使 $|\phi-\psi_F|\le\bar\sigma+\delta$，推力角與 $\psi_F$ 同號，條件 (S) 成立。位置有界，收斂到偏移
$$
e^\star=\frac{y^\star}{k_p},\qquad
y^\star=-\,g\tan\!\big(\bar\sigma+\delta-\sigma_s\big)\quad(\phi_1>0\text{ 時}),
$$
即飄移保護觸發後，期望力需偏離 $\bar\sigma+\delta-\sigma_s$ 才能讓實際推力垂直。（$\psi_F$ 在 $(\phi_1-\bar\sigma-\delta,\ \cdot\,)$ 時飄移保護不作用，$\theta_T\ge\phi_1-\sigma_s>0$，沒有其他零點，故平衡點唯一。）

(c) **兩者都沒有，且參考不可行（$|\phi_r|>\sigma_s$）：** $\phi\equiv\phi_r$，$\theta_T\in[\phi_r-\sigma_s,\ \phi_r+\sigma_s]$ 對所有 $y$ 同號，條件 (S) 不成立。以 $\phi_r>\sigma_s$ 為例，$\ddot e=-h\le-g\tan(\phi_r-\sigma_s)<0$，故
$$
e(t)\le e(0)+\dot e(0)\,t-\tfrac12 g\tan(\phi_r-\sigma_s)\,t^2\ \to-\infty ,
$$
位置以固定加速度發散。

**Remark 6（理想化假設與實際行為）：** (i) 實作的飄移保護經 $\tau_f=0.3$ s 低通、收回以 $\rho=45^\circ$/s 限速，$h$ 不再只是 $y$ 的函數，Proposition 3 的 $\dot{\mathcal W}\le0$ 不一定成立。此時系統可能在 $e^\star$ 附近形成極限環（漂移、拉回、收回、再飽和），實務上仍有界，但不一定收斂到平衡點。(ii) 姿態追蹤的暫態可由 Theorem 2 的串聯論證或奇異攝動（姿態遠快於平移）處理。(iii) 三維、純量增益時，以 $\Phi(\mathbf y)=\int_0^{\|\mathbf y\|}\|h(s\hat{\mathbf y})\|ds$ 取代積分，可得相同結論。(iv) 以 roll 平面模型模擬（參考 roll $35^\circ$ 維持 7 s、舵機 $30^\circ$）：兩者都有時最大漂移 1 cm；只有飄移保護時有界，最大 20 cm；兩者都沒有時 9 s 漂移 19 m，與 (a)–(c) 一致。

**結果總覽：**

| 結果 | 條件 | 結論 |
|---|---|---|
| Theorem 1 | 初始誤差在 $\Omega$ 內的子水平集合 | 永不飽和，全部誤差局部指數收斂 |
| Theorem 2 | 姿態在 Lee 的範圍內、力矩可行；姿態收斂後平移在吸引域內 | 姿態指數收斂（不受飽和影響），之後全部指數收斂 |
| Proposition 2 | 簡化模型（姿態固定、純量增益、方向保持飽和） | 位置全域漸近收斂，最後指數收斂 |
| Corollary 1 | 實作省略陀螺項與前饋 | 局部指數穩定或一致最終有界 |
| Corollary 2 | 參考不可行、$\sigma_Y$ 在實際可行範圍內 | 收斂到可行的 $R_d$，相對參考有殘差 $\max(\theta_1-\sigma_Y,0)$ |
| Proposition 3 | 平面準靜態模型、條件 (S) | 位置有界，收斂到平衡點（集合）$e^\star=y^\star/k_p$ |
| Corollary 3 | 同上 | (a) 有讓步且 $\sigma_Y<\sigma_s$：收斂到零；(b) 只有飄移保護：有界、偏移 $e^\star$；(c) 兩者都沒有且參考不可行：發散 |

---

### 2.4 控制輸出 $\mathbf u_r$ 與誤差動態總整理
**控制器輸出（送往第 3 章的控制分配）：**
$$
\boxed{\ \mathbf u_r=\begin{bmatrix}\mathbf u_{f,r}\\\mathbf u_{\tau,r}\end{bmatrix}=\begin{bmatrix}\mathbf F_B\\\boldsymbol\tau_B\end{bmatrix}\ }
$$
其中
$$
\mathbf f_d=m(\mathbf a_r+g\mathbf e_3+K_p\mathbf e_p+K_v\mathbf e_v),\qquad
\mathbf F_B=F_{\max}\,\mathrm{Sat}\Big(\tfrac{1}{F_{\max}}R^\top\mathbf f_d\Big)\quad(2.1),
$$
$$
\boldsymbol\tau_B=J\big(-k_R\mathbf e_R-K_\omega\mathbf e_\omega\big)+\boldsymbol\omega\times J\boldsymbol\omega-J\big([\boldsymbol\omega]_\times R^\top R_d\boldsymbol\omega_d-R^\top R_d\dot{\boldsymbol\omega}_d\big)\quad(2.2.2),
$$
$R_d$ 由 2.2.1 的姿態約束調節器給出；實作為 $\boldsymbol\tau_B^{\mathrm{imp}}=-J(K_R\mathbf e_R+K_\omega\boldsymbol\omega)$。

**分配目標與實際送出的力旋量（第 3 章）：**
$$
\boxed{\ \mathbf u_d=\begin{bmatrix}\mathbf u_{f,d}\\\mathbf u_{\tau,d}\end{bmatrix}=\mathrm{Proj}(\mathbf u_r)\ }\quad(3.3),\qquad
\boxed{\ M\mathbf f=\begin{bmatrix}\mathbf u_{f,d}\\ s\,\mathbf u_{\tau,d}\end{bmatrix},\ \ s=c+c_\tau\in[0,1]\ }\quad(3.9).
$$
可行時 $\mathbf u_d=\mathbf u_r$、$s=1$，即 $M\mathbf f=\mathbf u_r$（Proposition 1）。

**誤差動態（一般形式）。** 令 $\mathbf e_p=\mathbf p_r-\mathbf p$、$\mathbf e_v=\mathbf v_r-\mathbf v$，並將飽和、投影、力矩縮放、實作簡化與外力擾動（1.5）全部納入：
$$
\boxed{\begin{aligned}
\dot{\mathbf e}_p&=\mathbf e_v,\qquad
m\dot{\mathbf e}_v=-m\big(K_p\mathbf e_p+K_v\mathbf e_v\big)-\boldsymbol\gamma-\mathbf f_{\mathrm{ext}},\\
\dot{\mathbf e}_R&=\tfrac12\big(\operatorname{tr}(R^\top R_d)I-R^\top R_d\big)\mathbf e_\omega,\qquad
\dot{\mathbf e}_\omega=-k_R\mathbf e_R-K_\omega\mathbf e_\omega-J^{-1}\big(\boldsymbol\delta_\tau+\boldsymbol\Delta-\boldsymbol\tau_{\mathrm{ext}}\big)
\end{aligned}}
$$

| 誤差項 | 定義 | 來源 | 何時為零 |
|---|---|---|---|
| $\boldsymbol\gamma$ | $R\,\mathbf u_{f,d}-\mathbf f_d$ | 推力飽和（2.1.3）與力的投影（3.3） | 在 $\Omega$ 內（Lemma 1） |
| $\boldsymbol\delta_\tau$ | $\boldsymbol\tau_B-s\,\mathbf u_{\tau,d}$ | 分配縮放（3.9） | $\boldsymbol\tau_B$ 可達且 $s=1$ |
| $\boldsymbol\Delta$ | 陀螺項、$\boldsymbol\omega_d$ 前饋與阻尼差 | 實作簡化（Corollary 1） | 使用完整控制律 |
| $\mathbf f_{\mathrm{ext}},\boldsymbol\tau_{\mathrm{ext}}$ | 外力、外力矩 | 1.5 外力擾動 | 無外力 |

**各結果對應的特例。**
- 所有誤差項為零：(E1)–(E2)，Theorem 1 的局部指數穩定。
- 只有 $\boldsymbol\gamma\neq\mathbf 0$：(E3)，Theorem 2 的串聯穩定與 Proposition 2 的飽和收斂。
- 只有 $\boldsymbol\Delta\neq\mathbf 0$：Corollary 1 的穩健性與一致最終有界。
- roll 平面、$R=R_d$，把讓步、飄移保護與飽和併入 $h(y)$：(E4)，Proposition 3 與 Corollary 3 的有界性。
- 有界的 $\mathbf f_{\mathrm{ext}},\boldsymbol\tau_{\mathrm{ext}}$：與 $\boldsymbol\Delta$ 相同，以 Corollary 1 的方式得一致最終有界。

## 3 Control Allocation
令 $\mathbf u_r=[\mathbf u_{f,r};\mathbf u_{\tau,r}]=[\mathbf F_B;\boldsymbol\tau_B]$ 為控制器要求的力旋量（推力器模型一律採用 (1.3) 的 PX4 形式），$M=[M_f;M_\tau]$，$M_f=[R_z(\psi_1)\ \cdots\ R_z(\psi_N)]$，$M_\tau=[[\mathbf r_1]_\times R_z(\psi_1)\ \cdots\ [\mathbf r_N]_\times R_z(\psi_N)]$。先在 3.1 給出 $M$ 的擬反矩陣與零空間、3.2 給出各步共用的步長計算，接著分配分為五步：方向保持投影 → 無力矩基準 → TWA → PTE → 零空間內傾最佳化。

### 3.1 擬反矩陣與零空間
本機 $\psi_i=0$、$\mathbf r_i=(\pm l_x,\pm l_y,0)$ 且 $\sum_i\mathbf r_i=\mathbf 0$，力與力矩的交叉項相互抵消，$MM^\top$ 為對角矩陣：
$$
MM^\top=\mathrm{diag}\big(4,\ 4,\ 4,\ 4l_y^2,\ 4l_x^2,\ 4(l_x^2+l_y^2)\big),
$$
故擬反矩陣與零空間投影都有閉式解：
$$
M^\dagger=M^\top(MM^\top)^{-1}=M^\top\,\mathrm{diag}\Big(\tfrac14,\tfrac14,\tfrac14,\tfrac{1}{4l_y^2},\tfrac{1}{4l_x^2},\tfrac{1}{4(l_x^2+l_y^2)}\Big),\qquad
P_N=I_{12}-M^\dagger M .
$$
展開後（列依推力器 1–4 的 $(f_x,f_y,f_z)$ 排列，行依 $(F_x,F_y,F_z,\tau_x,\tau_y,\tau_z)$）：
$$
M^\dagger=\frac14\left[\begin{array}{cccccc}
1&0&0&0&0&-\frac{l_y}{\rho}\\
0&1&0&0&0&\frac{l_x}{\rho}\\
0&0&1&\frac{1}{l_y}&-\frac{1}{l_x}&0\\\hline
1&0&0&0&0&\frac{l_y}{\rho}\\
0&1&0&0&0&\frac{l_x}{\rho}\\
0&0&1&-\frac{1}{l_y}&-\frac{1}{l_x}&0\\\hline
1&0&0&0&0&-\frac{l_y}{\rho}\\
0&1&0&0&0&-\frac{l_x}{\rho}\\
0&0&1&\frac{1}{l_y}&\frac{1}{l_x}&0\\\hline
1&0&0&0&0&\frac{l_y}{\rho}\\
0&1&0&0&0&-\frac{l_x}{\rho}\\
0&0&1&-\frac{1}{l_y}&\frac{1}{l_x}&0
\end{array}\right],\qquad \rho\triangleq l_x^2+l_y^2.
$$
每一個 $3\times6$ 區塊為 $\big[\tfrac14 I_3\ \big|\ -[\mathbf r_i]_\times D_\tau\big]$。力的部分平均分給四顆推力器；$\tau_x,\tau_y$ 只用垂直推力差產生，$\tau_z$ 只用水平切向推力產生。$M^\dagger M$ 的第 $(i,j)$ 個 $3\times3$ 區塊為
$$
\big[M^\dagger M\big]_{ij}=\tfrac14 I_3-[\mathbf r_i]_\times D_\tau[\mathbf r_j]_\times,\quad D_\tau=\mathrm{diag}\Big(\tfrac{1}{4l_y^2},\tfrac{1}{4l_x^2},\tfrac{1}{4\rho}\Big).
$$

**$M$ 的零空間（內力模態）。** $M\in\mathbb R^{6\times12}$ 的秩為 6，零空間為 6 維。以推力器順序（1 左前、2 右前、3 左後、4 右後）寫出各推力器的 $(f_x,f_y,f_z)$，一組基底為

| 基底 | $f_x$（1, 2, 3, 4） | $f_y$ | $f_z$ | 物理意義 |
|---|---|---|---|---|
| $\mathbf n_1$ | $(1,1,-1,-1)$ | $\mathbf 0$ | $\mathbf 0$ | 前兩顆向前、後兩顆向後：前後拉伸 |
| $\mathbf n_2$ | $(1,-1,-1,1)$ | $\mathbf 0$ | $\mathbf 0$ | 左側前後拉開、右側前後夾緊（$x$ 方向剪切） |
| $\mathbf n_3$ | $\mathbf 0$ | $(1,-1,1,-1)$ | $\mathbf 0$ | 左兩顆向左、右兩顆向右：左右拉伸 |
| $\mathbf n_4$ | $\mathbf 0$ | $(1,-1,-1,1)$ | $\mathbf 0$ | 前排左右拉開、後排左右夾緊（$y$ 方向剪切） |
| $\mathbf n_5$ | $\mathbf 0$ | $\mathbf 0$ | $(1,-1,-1,1)$ | 左前與右後向上、右前與左後向下：扭轉（鞍形） |
| $\mathbf n_6$ | $l_x(1,-1,1,-1)$ | $l_y(1,1,-1,-1)$ | $\mathbf 0$ | 對角徑向：左前、右後沿徑向向外，右前、左後沿徑向向內 |

$$
N_M=\big[\mathbf n_1\ \cdots\ \mathbf n_6\big]=\left[\begin{array}{cccccc}
1&1&0&0&0&l_x\\
0&0&1&1&0&l_y\\
0&0&0&0&1&0\\\hline
1&-1&0&0&0&-l_x\\
0&0&-1&-1&0&l_y\\
0&0&0&0&-1&0\\\hline
-1&-1&0&0&0&l_x\\
0&0&1&-1&0&-l_y\\
0&0&0&0&-1&0\\\hline
-1&1&0&0&0&-l_x\\
0&0&-1&1&0&-l_y\\
0&0&0&0&1&0
\end{array}\right]\in\mathbb R^{12\times6},\qquad MN_M=\mathbf 0 .
$$
六個基底兩兩正交，$\|\mathbf n_k\|^2=4$（$k=1,\dots,5$）、$\|\mathbf n_6\|^2=4\rho$，所以零空間投影也有閉式解：
$$
P_N=I_{12}-M^\dagger M=N_M(N_M^\top N_M)^{-1}N_M^\top=\frac14\sum_{k=1}^{5}\mathbf n_k\mathbf n_k^\top+\frac{1}{4\rho}\,\mathbf n_6\mathbf n_6^\top.
$$
這些模態的總力與總力矩皆為零。往內傾的推力 $\mathbf f_i\propto-(x_i,y_i,0)$ 等於 $-(l_x\mathbf n_1+l_y\mathbf n_3)$，完全落在零空間內；反向的外傾 $l_x\mathbf n_1+l_y\mathbf n_3$ 亦同。所以 3.7 的內傾最佳化不改變力旋量。

此處 $l_x,l_y$ 是**方向權重**而非長度：$l_x\mathbf n_1+l_y\mathbf n_3$ 讓每顆推力器的水平分量為 $(\pm l_x,\pm l_y)\parallel\mathbf r_{i,xy}$，正好沿力臂徑向，大小為 $r=\sqrt{l_x^2+l_y^2}$；單位徑向模態為 $(l_x\mathbf n_1+l_y\mathbf n_3)/r$。若取 $\mathbf n_1+\mathbf n_3$，每顆的水平分量為 $(\pm1,\pm1)$，方向固定在 $45^\circ$ 對角線，只有在 $l_x=l_y$ 時才是徑向。本機為 450 mm 軸距的正方形機架（$l_x=l_y=0.16$ m），兩者恰好重合，內傾方向即 $-(\mathbf n_1+\mathbf n_3)$；長方形機架則須用 $l_x,l_y$ 加權。兩者都在零空間內，都不改變力旋量。傾斜**多少度**不由基底決定，而由係數大小相對於垂直推力決定（見 3.7）。

**力零空間與力矩零空間。** 只要求總力不變時，使用 $M_f\in\mathbb R^{3\times12}$ 的零空間；只要求總力矩不變時，使用 $M_\tau\in\mathbb R^{3\times12}$ 的零空間。兩者都是 9 維，共用 $N_M$，各自再多三個模態：
- 力矩模態（總力為零）：$\mathbf m_x$ 為 $f_z=(1,-1,1,-1)$（左側上、右側下，roll）；$\mathbf m_y$ 為 $f_z=(1,1,-1,-1)$（前排上、後排下，pitch）；$\mathbf m_z$ 為 $f_x=l_y(-1,1,-1,1)$、$f_y=l_x(1,1,-1,-1)$（切向逆時針，yaw）。
- 平移模態（總力矩為零，因 $\sum_i\mathbf r_i=\mathbf 0$）：$\mathbf t_x,\mathbf t_y,\mathbf t_z$ 為四顆推力器朝同一軸向各出 1。

$$
N_f=\big[\,N_M\ \big|\ \mathbf m_x\ \mathbf m_y\ \mathbf m_z\,\big]=\left[\begin{array}{cccccc|ccc}
1&1&0&0&0&l_x&0&0&-l_y\\
0&0&1&1&0&l_y&0&0&l_x\\
0&0&0&0&1&0&1&1&0\\\hline
1&-1&0&0&0&-l_x&0&0&l_y\\
0&0&-1&-1&0&l_y&0&0&l_x\\
0&0&0&0&-1&0&-1&1&0\\\hline
-1&-1&0&0&0&l_x&0&0&-l_y\\
0&0&1&-1&0&-l_y&0&0&-l_x\\
0&0&0&0&-1&0&1&-1&0\\\hline
-1&1&0&0&0&-l_x&0&0&l_y\\
0&0&-1&1&0&-l_y&0&0&-l_x\\
0&0&0&0&1&0&-1&-1&0
\end{array}\right]\in\mathbb R^{12\times9},\qquad M_fN_f=\mathbf 0
$$
$$
N_\tau=\big[\,N_M\ \big|\ \mathbf t_x\ \mathbf t_y\ \mathbf t_z\,\big]=\left[\begin{array}{cccccc|ccc}
1&1&0&0&0&l_x&1&0&0\\
0&0&1&1&0&l_y&0&1&0\\
0&0&0&0&1&0&0&0&1\\\hline
1&-1&0&0&0&-l_x&1&0&0\\
0&0&-1&-1&0&l_y&0&1&0\\
0&0&0&0&-1&0&0&0&1\\\hline
-1&-1&0&0&0&l_x&1&0&0\\
0&0&1&-1&0&-l_y&0&1&0\\
0&0&0&0&-1&0&0&0&1\\\hline
-1&1&0&0&0&-l_x&1&0&0\\
0&0&-1&1&0&-l_y&0&1&0\\
0&0&0&0&1&0&0&0&1
\end{array}\right]\in\mathbb R^{12\times9},\qquad M_\tau N_\tau=\mathbf 0
$$
$$
M_\tau\big[\mathbf m_x\ \mathbf m_y\ \mathbf m_z\big]=\mathrm{diag}\big(4l_y,\ -4l_x,\ 4\rho\big),\qquad
M_f\big[\mathbf t_x\ \mathbf t_y\ \mathbf t_z\big]=4I_3,\qquad \rho=l_x^2+l_y^2 .
$$
三個力矩模態的示意見 `pte_modes.pdf`。

**正交分解。** $\{\mathbf t_x,\mathbf t_y,\mathbf t_z,\mathbf m_x,\mathbf m_y,\mathbf m_z,\mathbf n_1,\dots,\mathbf n_6\}$ 兩兩正交，將 $\mathbb R^{12}$ 分成三塊：

| 子空間 | 維度 | 產生力 | 產生力矩 | 屬於 |
|---|---|---|---|---|
| $\operatorname{span}\{\mathbf t_x,\mathbf t_y,\mathbf t_z\}$ | 3 | ✓ | ✗ | $\mathcal N(M_\tau)$ |
| $\operatorname{span}\{\mathbf m_x,\mathbf m_y,\mathbf m_z\}$ | 3 | ✗ | ✓ | $\mathcal N(M_f)$ |
| $\mathcal N(M)=\operatorname{span}\{\mathbf n_1,\dots,\mathbf n_6\}$ | 6 | ✗ | ✗ | 兩者共有 |

$$
\mathcal N(M_f)=\mathcal N(M)\oplus\operatorname{span}\{\mathbf m_x,\mathbf m_y,\mathbf m_z\},\qquad
\mathcal N(M_\tau)=\mathcal N(M)\oplus\operatorname{span}\{\mathbf t_x,\mathbf t_y,\mathbf t_z\},
$$
且 $M^\dagger$ 的六欄恰為 $\mathbf t$ 與 $\mathbf m$ 模態：
$$
M^\dagger=\big[\mathbf t_x\ \mathbf t_y\ \mathbf t_z\ \mathbf m_x\ \mathbf m_y\ \mathbf m_z\big]\,
\mathrm{diag}\Big(\tfrac14,\tfrac14,\tfrac14,\tfrac{1}{4l_y},-\tfrac{1}{4l_x},\tfrac{1}{4\rho}\Big).
$$
因此無力矩基準（3.4）只用 $\mathbf t$ 模態；PTE（3.6）在四顆推力器皆可用時只用 $\mathbf m$ 模態（最小範數解自動排除 $N_M$ 成分，$\mathbf f_\Delta=M^\dagger[\mathbf 0;\Delta\boldsymbol\tau]$），有推力器飽和被移除時則改用剩餘推力器的力零空間；NITO（3.7）只用 $\mathcal N(M)$ 中的 $\hat{\mathbf n}_{\mathrm{in}}$。三步使用互相正交的子空間，彼此不干擾。

### 3.2 步長計算：射線與可行集邊界的交點
TWA 的步長 $d$、PTE 的步長 $d'$ 與 NITO 的縮放 $k$ 都是同一個問題：從目前的分配 $\mathbf f$ 沿方向 $\mathbf q\in\mathbb R^{12}$ 前進，最多能走多遠而不讓任何推力器離開可行集 $\mathcal U_{f,i}$（1.6）。三者共用同一個程序（韌體 `calc_saturated_agent_id`）：
$$
\big(t^\star,\ i^\star\big)=\mathrm{RayStep}\big(\mathbf f,\ \mathbf q,\ \mathcal A,\ \bar t\big),\qquad
t^\star=\min\Big(\bar t,\ \min_{i\in\mathcal A}t_i\Big),\qquad i^\star=\arg\min_{i\in\mathcal A}t_i ,
$$
其中 $\mathcal A$ 為要檢查的推力器集合、$\bar t$ 為步長上限，$t_i$ 是第 $i$ 顆推力器沿射線 $\mathbf p+t\mathbf q_i$（$\mathbf p=\mathbf f_i$）最先碰到邊界的 $t>0$。

**單顆推力器的三個邊界。** 由 PX4 推力器模型 $\eta_y=\operatorname{atan2}(f_x,f_z)$、$\eta_x=\arcsin(-f_y/\|\mathbf f\|)$：$\eta_y$ 只與 $f_x/f_z$ 有關，固定值的集合是包含 $y$ 軸的平面（以 $y$ 軸為極軸的「經線」）；$\eta_x$ 是推力與 $xz$ 平面的夾角，固定值的集合是以 $y$ 軸為軸心的圓錐面（「緯線」）；推力大小則為球面。

- $\eta_y$ 邊界（平面 $f_x=s\,f_z\tan\sigma_y$）：
$$
t_y=\frac{s\,p_z\tan\sigma_y-p_x}{q_x-s\,q_z\tan\sigma_y};
$$
- $\eta_x$ 邊界（錐面 $f_y^2=\tan^2\sigma_x(f_x^2+f_z^2)$）：$at^2+2bt+c=0$ 的最小正根，
$$
a=q_x^2+q_z^2-\frac{q_y^2}{\tan^2\sigma_x},\quad
b=p_xq_x+p_zq_z-\frac{p_yq_y}{\tan^2\sigma_x},\quad
c=p_x^2+p_z^2-\frac{p_y^2}{\tan^2\sigma_x};
$$
- 推力邊界（球面 $\|\mathbf f\|=T_{\mathrm{bd}}$）：
$$
t_T=\frac{-\mathbf p^\top\mathbf q+\sqrt{(\mathbf p^\top\mathbf q)^2-\|\mathbf q\|^2\big(\|\mathbf p\|^2-T_{\mathrm{bd}}^2\big)}}{\|\mathbf q\|^2}.
$$

| 邊界 | 形狀 | 方程式 | 解法 |
|---|---|---|---|
| $\eta_y$ 上下限 | 平面 $f_x=s\,f_z\tan\sigma_y$ | 一次方程 | $t_y$ 直接相除；射線與平面平行時記為 $\infty$ |
| $\eta_x$ 上下限 | 錐面 $f_y^2=\tan^2\sigma_x(f_x^2+f_z^2)$ | 二次方程 $at^2+2bt+c=0$ | 判別式 $b^2-ac<0$ 記為 $\infty$；$a\approx0$ 時退化為 $t=-c/(2b)$；否則取最小正根 |
| 推力上下限 | 球面 $\lVert\mathbf f\rVert=T_{\mathrm{bd}}$ | 二次方程 $\lVert\mathbf q\rVert^2t^2+2\,\mathbf p^\top\mathbf q\,t+\lVert\mathbf p\rVert^2-T_{\mathrm{bd}}^2=0$ | 取正根；判別式為負記為 $\infty$ |

**上下限的選擇與越界處理。** 依增量方向的符號決定碰到的是上限還是下限：$\eta_y$ 增量為正取 $s=+1$（$+\sigma_y$），否則 $s=-1$；$\eta_x$ 同理取 $\pm\sigma_x$；推力增加取 $T_{\mathrm{bd}}=T_{\max}$，否則 $T_{\min}$（韌體以 `inverse_transform_on_tangent_plane` 求角度與推力的增量方向）。若起點已越過所選邊界且仍朝外移動，令 $t_i=0$。每顆取 $t_i=\min(t_y,t_x,t_T)$。

**三種步長的對應。**

| 步驟 | 方向 $\mathbf q$ | 檢查集合 $\mathcal A$ | 上限 $\bar t$ | 結果 |
|---|---|---|---|---|
| TWA（3.5）第 $k$ 步 | $\mathbf f_c^{(k)}=M_\varepsilon^\dagger\mathbf u_\Delta$ | 未飽和的 $\mathcal N_\varepsilon$ | $1-c$ | $d_k=t^\star$，並移除 $i^\star$；$c\leftarrow c+d_k$ |
| PTE（3.6）第 $l$ 步 | $\mathbf f_\Delta^{(l)}$ | 未飽和的 $\mathcal N_\varepsilon$ | $1-c-c_\tau$ | $d'_l=t^\star$，並移除 $i^\star$；$c_\tau\leftarrow c_\tau+d'_l$ |
| NITO（3.7） | $\beta\,\hat{\mathbf n}_{\mathrm{in}}$ | 全部推力器 | $1$ | $k=t^\star$ |

$c$、$c_\tau$ 是步長的累加值，上限 $1-c$、$1-c-c_\tau$ 保證累加後不超過 1；NITO 的 $k$ 不累加，因為內傾項屬於 $\mathcal N(M)$。

**性質。** (i) 閉式、不需迭代：每顆推力器只解一次一元一次或二次方程式，計算量與推力器數成正比。(ii) 沒有線性化誤差：邊界直接以推力向量 $\mathbf f$ 表示，交點是精確值。(iii) $\mathcal U_{f,i}$ 中的 $\eta_x$ 限制（兩錐面之間的帶狀區域）並非凸集合，射線離開後可能再進入，因此取「最小正根」即第一次離開的位置，保證整段 $[0,t^\star]$ 都可行。(iv) 邊界使用全域限制 $\sigma_x,\sigma_y,T_{\min},T_{\max}$；若考慮舵機速率，改用局部可行集（LAFS，實作中未啟用）。

### 3.3 方向保持投影
**本節輸出（分配目標）：**
$$
\boxed{\ \mathbf u_d=\begin{bmatrix}\mathbf u_{f,d}\\\mathbf u_{\tau,d}\end{bmatrix}=\mathrm{Proj}(\mathbf u_r),\qquad
\mathbf u_{f,d}=\mathrm{Proj}_{\tilde{\mathcal U}_f}(\mathbf u_{f,r}),\qquad
\mathbf u_{\tau,d}=\mathbf u_{\tau,r}\ }
$$
力先保住垂直分量、再把側向縮進橢圓錐、最後限制總推力；力矩不預先縮放，由 TWA 與 PTE 保持方向、只縮放大小；以力為條件的 AMS 給出保證可精確達成的縮放比例 $\lambda_A$。力可行時 $\mathbf u_d=\mathbf u_r$。細節如下。

**力（投影到 $\tilde{\mathcal U}_f$，垂直優先）：**
$$
u_{f,z}\leftarrow\operatorname{sat}_{[NT_{\min},\,NT_{\max}]}(u_{f,z}),
$$
$$
e=\Big(\frac{u_{f,x}}{u_{f,z}\tan\sigma_y}\Big)^2+\Big(\frac{u_{f,y}}{u_{f,z}\tan\sigma_x}\Big)^2,\qquad
\mathbf u_{f,xy}\leftarrow\frac{\mathbf u_{f,xy}}{\sqrt e}\ \ (e>1),
$$
$$
\mathbf u_{f,d}=\mathbf u_f\cdot\min\Big(1,\ \frac{NT_{\max}}{\|\mathbf u_f\|}\Big).
$$
**以力為條件的 AMS 內近似（$\mathcal T_A$）。** 1.7(b) 的精確集合 $\mathcal T(\mathbf F_B)$ 一般沒有解析形式。取每顆推力器可行集的凸內近似
$$
\mathcal U^c_{f,i}=\big\{\mathbf f:\ |f_x|\le f_z\tan\sigma_y,\ |f_y|\le f_z\tan\sigma_x,\ f_z\ge T_{\min},\ \|\mathbf f\|\le T_{\max}\big\}\subseteq\mathcal U_{f,i}
$$
（因 $\sqrt{f_x^2+f_z^2}\ge f_z$、$\|\mathbf f\|\ge f_z$），並以偽逆的固定分配 $\mathbf f_i=\tfrac14\mathbf F_B+A_i\boldsymbol\tau$（$A_i$ 為 $M^\dagger$ 力矩三欄中第 $i$ 顆的區塊，見 3.1）定義
$$
\boxed{\ \mathcal T_A(\mathbf F_B)=\Big\{\boldsymbol\tau:\ \tfrac14\mathbf F_B+A_i\boldsymbol\tau\in\mathcal U^c_{f,i},\ i=1,\dots,4\Big\}\subseteq\mathcal T(\mathbf F_B)\ }
$$
逐顆展開：
$$
f_{z,i}=\frac{F_z}{4}+\frac{y_i\,\tau_x}{4l_y^2}-\frac{x_i\,\tau_y}{4l_x^2},\qquad
f_{x,i}=\frac{F_x}{4}-\frac{y_i\,\tau_z}{4\rho},\qquad
f_{y,i}=\frac{F_y}{4}+\frac{x_i\,\tau_z}{4\rho},\qquad \rho=l_x^2+l_y^2 .
$$
前三類約束（$\pm f_{x,i}\le f_{z,i}\tan\sigma_y$、$\pm f_{y,i}\le f_{z,i}\tan\sigma_x$、$f_{z,i}\ge T_{\min}$）對 $\boldsymbol\tau$ 為線性，四顆共 20 個半空間；推力上限為 4 個球：
$$
\mathcal T_A(\mathbf F_B)=\big\{\boldsymbol\tau:\ \mathbf h_j^\top\boldsymbol\tau\le b_j(\mathbf F_B),\ j=1,\dots,20\big\}\ \cap\ \bigcap_{i=1}^4\big\{\boldsymbol\tau:\ \|\tfrac14\mathbf F_B+A_i\boldsymbol\tau\|\le T_{\max}\big\},
$$
其中 $b_j$ 為 $F_x/4,F_y/4,F_z/4$ 的線性函數。性質：
- 凸集合，依賴完整的 $\mathbf F_B$；roll–pitch 截面為菱形（roll 與 pitch 共用每顆的 $f_z$）。
- 集合內任一力矩可由 $\tfrac14\mathbf F_B+A_i\boldsymbol\tau$ 一步精確達成，且從基準出發的整段都可行（凸性），即 3.5 TWA 第一步可走滿 $d_1=1$（見 Proposition 1）。
- 內接球半徑（保證可用的力矩大小）：
$$
\underline\tau(\mathbf F_B)=\min\Big\{\min_j\frac{b_j(\mathbf F_B)}{\|\mathbf h_j\|},\ \frac{T_{\max}-\|\mathbf F_B\|/4}{\max_i\|A_i\|_2}\Big\}.
$$
- 數值（$m=2.0$ kg、$\sigma_x=\sigma_y=30^\circ$、$T\in[1.17,9.015]$ N、$l_x=l_y=0.16$ m，$\max_i\|A_i\|_2=2.21$ m$^{-1}$）：

| 推力相對機體 $z$ 軸的傾角 | 0° | 10° | 15° | 20° | 25° |
|---|---|---|---|---|---|
| $\mathcal T_A$ 的純 roll / yaw 上限（N·m） | 2.39 / 3.62 | — | 1.68 / 1.94 | — | 0.60 / 0.70 |
| 精確 $\mathcal T$（含零空間）的純 roll / yaw（N·m） | 2.39 / 3.62 | — | 2.39 / 2.78 | — | 2.05 / 2.15 |
| $\underline\tau(\mathbf F_B)$（N·m） | 1.69 | 1.31 | 1.01 | 0.70 | 0.36 |

懸停時 $\mathcal T_A$ 與精確集合相同；推力相對機體傾斜時偏保守，因為未使用零空間重新分配。因此 $\mathcal T_A$ 用於證明（保證可行），線上分配仍由 TWA 與 PTE 利用零空間超越 $\mathcal T_A$。

**力矩（保證可達的縮放比例）：** 以上述 $\mathcal T_A(\mathbf u_{f,d})$ 求沿 $\mathbf u_{\tau,r}$ 的最大縮放比例：
$$
\lambda_A=\min\Big(1,\ \min_{j:\ \mathbf h_j^\top\mathbf u_{\tau,r}>0}\frac{b_j(\mathbf u_{f,d})}{\mathbf h_j^\top\mathbf u_{\tau,r}},\ \lambda_{T}\Big),
$$
$\lambda_T$ 為 $\|\tfrac14\mathbf u_{f,d}+A_i\lambda\mathbf u_{\tau,r}\|=T_{\max}$ 的最小正根（四顆取最小）。$\lambda_A\mathbf u_{\tau,r}$ 是保證可由偽逆一步精確達成的部分；這個縮放與 TWA 第一步沿 $M^\dagger[\mathbf 0;\mathbf u_{\tau,r}]$ 求得的步長 $d_1$ 相同（以凸內近似 $\mathcal U^c_{f,i}$ 計算時），因此不另外預先縮放：$\mathbf u_{\tau,d}=\mathbf u_{\tau,r}$ 直接交給 TWA，第一步的步長就是 $\lambda_A$。後續步與 PTE 只會增加沿同一方向的力矩，因此 3.9 的最終縮放比例滿足 $s\ge\lambda_A$，且 $\mathbf u_{\tau,r}\in\mathcal T_A(\mathbf u_{f,d})$ 時 $s=1$（Proposition 1）；超出 $\mathcal T_A$ 的部分由零空間繼續分配，力仍精確、力矩方向不變。機上的實作也是如此。為使 $\mathcal T_A(\mathbf u_{f,d})$ 非空且保有力矩能力，力的投影應使 $\tfrac14\mathbf u_{f,d}$ 位於 $\mathcal U^c_{f,i}$ 內部（例如推力錐 $\bar\sigma$ 小於舵機行程，見 Lemma 1）。得到分配目標 $\mathbf u_d=[\mathbf u_{f,d};\mathbf u_{\tau,d}]$。

### 3.4 無力矩基準（Torque-free baseline）
$$
\mathbf f_i^{(0)}=\frac{\mathbf u_{f,d}}{N},\qquad i=1,\dots,N,
$$
$$
M_f\mathbf f^{(0)}=\mathbf u_{f,d},\qquad
M_\tau\mathbf f^{(0)}=\Big(\frac1N\sum_i[\mathbf r_i]_\times\Big)\mathbf u_{f,d}=\mathbf 0\quad\Big(\textstyle\sum_i\mathbf r_i=\mathbf 0,\ \psi_i=0\Big).
$$
因為 $\mathbf u_{f,d}\in\tilde{\mathcal U}_f$，平分的 $\mathbf f_i^{(0)}$ 必在 $\mathcal U_{f,i}$ 內。若機架不對稱，改用 $\mathbf f^{(0)}=M^\dagger[\mathbf u_{f,d};\mathbf 0]$。於是力已精確達成，剩下只需要分配力矩：
$$
\mathbf u_\Delta=\mathbf u_d-M\mathbf f^{(0)}=\begin{bmatrix}\mathbf 0\\ \mathbf u_{\tau,d}\end{bmatrix}.
$$

### 3.5 Truncated Wrench Allocation（TWA）
令 $\mathcal N_\varepsilon$ 為未飽和推力器集合（初始為全部），$c=0$：
$$
\mathbf f_c=M_{\varepsilon}^{\dagger}\,\mathbf u_\Delta\qquad(\text{只對 }\mathcal N_\varepsilon\text{ 的欄}),
$$
$$
d=\max\Big\{d\in[0,\ 1-c]:\ \mathbf f_i+d\,\mathbf f_{c,i}\in\mathcal U_{f,i},\ \forall i\in\mathcal N_\varepsilon\Big\},
$$
$$
\mathbf f\leftarrow\mathbf f+d\,\mathbf f_c,\qquad c\leftarrow c+d,\qquad
\mathcal N_\varepsilon\leftarrow\mathcal N_\varepsilon\setminus\{i^\star\},
$$
$i^\star$ 為最先碰到邊界的推力器；$d$ 與 $i^\star$ 由 3.2 的程序求得（$\mathbf q=\mathbf f_c$、$\mathcal A=\mathcal N_\varepsilon$、$\bar t=1-c$）。當 $c=1$、$\operatorname{rank}(M_\varepsilon)<6$ 或沒有推力器飽和時停止。可行集 $\mathcal U_{f,i}$ 使用全域限制（1.6）；若考慮舵機速率，可改用局部可行集 $|\eta_{j,i}-\eta_{j,i}^-|\le\Delta\sigma_j$（LAFS，實作中未啟用）。每一步都精確產生 $d\,\mathbf u_\Delta$，所以
$$
M\mathbf f=M\mathbf f^{(0)}+c\,\mathbf u_\Delta=\begin{bmatrix}\mathbf u_{f,d}\\ c\,\mathbf u_{\tau,d}\end{bmatrix},\qquad c\in[0,1].
$$

### 3.6 Post Torque Enhancement（PTE）
TWA 停在 $c<1$ 時，在**力的零空間**中繼續分配剩下的力矩，令 $c_\tau=0$、$\mathcal N_\varepsilon$ 重設為全部：
$$
N_{f,\varepsilon}=\mathcal N\big(M_{f,\varepsilon}\big),\qquad
M_{\tau\varepsilon}=M_{\tau,\varepsilon}N_{f,\varepsilon},
$$
$$
\mathbf f_\Delta=N_{f,\varepsilon}\,M_{\tau\varepsilon}^{\dagger}\,\big(\mathbf u_{\tau,d}-M_\tau\mathbf f^{(0)}\big),
$$
$$
d=\max\Big\{d\in[0,\ 1-c-c_\tau]:\ \mathbf f_i+d\,\mathbf f_{\Delta,i}\in\mathcal U_{f,i}\Big\},\qquad
\mathbf f\leftarrow\mathbf f+d\,\mathbf f_\Delta,\qquad c_\tau\leftarrow c_\tau+d ,
$$
其中 $d$ 同樣由 3.2 的程序求得（$\mathbf q=\mathbf f_\Delta$、$\bar t=1-c-c_\tau$），並移除飽和的推力器，直到 $c+c_\tau=1$ 或 $\operatorname{rank}(M_{\tau\varepsilon})<3$。因為 $M_f\mathbf f_\Delta=\mathbf 0$，力不受影響：
$$
M\mathbf f=\begin{bmatrix}\mathbf u_{f,d}\\ (c+c_\tau)\,\mathbf u_{\tau,d}\end{bmatrix},\qquad c+c_\tau\in[0,1].
$$
**性質：** 力精確等於投影後的 $\mathbf u_{f,d}$；力矩方向永遠與 $\mathbf u_{\tau,d}$ 相同，只有大小被縮放。

### 3.7 Null-space Inward-Tilt Optimization
在不改變力旋量的前提下，沿 3.1 的徑向零空間模態把推力器往機體中心傾斜。

**單位內傾模態。** 由 3.1，
$$
\hat{\mathbf n}_{\mathrm{in}}=-\frac{1}{r}\big(l_x\mathbf n_1+l_y\mathbf n_3\big)\in\mathcal N(M),\qquad r=\sqrt{l_x^2+l_y^2},
$$
其第 $i$ 個區塊為 $\hat{\mathbf n}_{\mathrm{in},i}=[\boldsymbol\iota_i;\,0]$，$\boldsymbol\iota_i=-\mathbf r_{i,xy}/\|\mathbf r_{i,xy}\|$ 是推力器 $i$ 指向機體中心的水平單位向量，且 $\|\hat{\mathbf n}_{\mathrm{in}}\|^2=4$。

**目標傾角 $\gamma$ 的定義。** $\gamma$ 是推力向量與機體 $z$ 軸的夾角，在包含 $z$ 軸與該推力器力臂的鉛直平面內量測：
$$
\tan\gamma_i=\frac{\langle\mathbf f_{i,xy},\boldsymbol\iota_i\rangle}{f_{z,i}},
$$
$\gamma>0$ 為內傾、$\gamma<0$ 為外傾。

**係數。** 每顆推力器想要的徑向水平分量為 $f_{z,i}\tan\gamma$。將目標 $\mathbf d$（第 $i$ 區塊為 $[f_{z,i}\tan\gamma\,\boldsymbol\iota_i;\,0]$）投影到 $\hat{\mathbf n}_{\mathrm{in}}$，並扣除 $\mathbf f$ 已有的同方向分量：
$$
\beta=\frac{\langle\hat{\mathbf n}_{\mathrm{in}},\mathbf d-\mathbf f\rangle}{\|\hat{\mathbf n}_{\mathrm{in}}\|^2}
=\frac{F_z}{4}\tan\gamma-\frac14\langle\hat{\mathbf n}_{\mathrm{in}},\mathbf f\rangle,\qquad F_z=\sum_i f_{z,i}.
$$
若 $\mathbf f$ 只含 $M^\dagger$ 的列空間成分，第二項為零。

**更新。**
$$
k=\min\Big(\max\big\{d\ge0:\ \mathbf f_i+d\,\beta\,\hat{\mathbf n}_{\mathrm{in},i}\in\mathcal U_{f,i},\ \forall i\big\},\ 1\Big),\qquad
\mathbf f\leftarrow\mathbf f+k\,\beta\,\hat{\mathbf n}_{\mathrm{in}}.
$$
因為 $M\hat{\mathbf n}_{\mathrm{in}}=\mathbf 0$ 精確成立，$M(k\beta\hat{\mathbf n}_{\mathrm{in}})=\mathbf 0$，此步驟不改變 3.6 的結果 $M\mathbf f$，也不需要正則化或容差檢查。

**$\beta$ 的意義（目標內傾量，單位 N）。** $\hat{\mathbf n}_{\mathrm{in}}$ 每個區塊是指向中心的水平單位向量，所以 $\beta$ 就是每顆推力器要加上的內傾水平力。第一項 $\tfrac{F_z}{4}\tan\gamma$ 是目標值：以平均垂直推力計，水平分量為 $\tfrac{F_z}{4}\tan\gamma$ 時推力與機體 $z$ 軸夾 $\gamma$。第二項扣除 $\mathbf f$ 已有的平均內傾分量，使此步驟是把內傾量「設定」為目標，而非每週期累加；$M^\dagger$ 所得的部分與零空間正交，此項為零，只有 PTE 或飽和留下內傾成分時才不為零。例：懸停 $T=mg/4=4.316$ N、$\gamma=15^\circ$ 時 $\beta=T\tan15^\circ\approx1.16$ N；正方形機架下每軸各 $1.16/\sqrt2\approx0.82$ N。

**$k$ 的意義（可行縮放，$0\le k\le1$）。** $k$ 是沿 $\beta\hat{\mathbf n}_{\mathrm{in}}$ 最多能走的比例，使四顆推力器仍在 $\mathcal U_{f,i}$ 內（萬向架角度、推力不越界）。$k=1$ 表示完全達到目標傾角；$0<k<1$ 表示只達成一部分（例如機體 roll 25° 懸停時部分舵機已接近上限）；$k=0$ 表示沒有空間，此步不執行。因內傾項屬於 $\mathcal N(M)$，任何 $k$ 都不改變力旋量，$k$ 只確保不因內傾而越界。

**$k$ 的計算。** 以 3.2 的程序求得：$\mathbf q=\beta\,\hat{\mathbf n}_{\mathrm{in}}$、檢查全部推力器、上限 $\bar t=1$，即 $k=\min\big(1,\min_i t_i\big)$。

**性質。**
- 懸停（$f_{z,i}=T=mg/4$）：$\beta=T\tan\gamma$，四顆的傾角都恰為 $\gamma$，$f_{z,i}$ 不變，$\|\mathbf f_i\|=T/\cos\gamma$（$\gamma=15^\circ$ 時多 3.5%，$20^\circ$ 時多 6.4%）。
- 一般飛行：$\gamma$ 為「以平均垂直推力計」的徑向傾角，第 $i$ 顆的實際傾角為 $\arctan\big(\langle\mathbf f_{i,xy},\boldsymbol\iota_i\rangle/f_{z,i}\big)$；垂直推力較小的推力器傾得較多。
- 萬向架角度：徑向方向與 $x$ 軸夾 $\arctan(l_y/l_x)$；本機 $l_x=l_y=0.16$ m 為 $45^\circ$，兩軸角度接近，懸停 $\gamma=15^\circ$ 時 $|\eta_x|\approx10.5^\circ$、$|\eta_y|\approx10.7^\circ$。
- 外傾取 $\gamma<0$，所有結果對稱。

### 3.8 推力向量轉成推力與萬向架角度
$$
T_i=\|\mathbf f_i\|,\qquad
\eta_{x,i}=\arcsin\!\Big(-\frac{f_{y,i}}{T_i}\Big),\qquad
\eta_{y,i}=\operatorname{atan2}\big(f_{x,i},\ f_{z,i}\big),
$$
再映射到致動器命令：
$$
u_{m,i}=\frac{T_i-T_0}{c_l},\qquad
u_{s,ij}=\frac{2\,g_{ij}\,\eta_{j,i}}{\eta^{\max}_{ij}-\eta^{\min}_{ij}},\quad j\in\{x,y\}.
$$

### 3.9 分配結果的整合
**一般形式。** 3.3–3.7 依序產生的各項直接相加：
$$
\boxed{\ \mathbf f=\underbrace{\mathbf f^{(0)}}_{\text{3.4 力的基準}}
+\underbrace{\sum_{k}d_k\,\mathbf f_c^{(k)}}_{\text{3.5 TWA}}
+\underbrace{\sum_{l}d'_l\,\mathbf f_\Delta^{(l)}}_{\text{3.6 PTE}}
+\underbrace{k\,\beta\,\hat{\mathbf n}_{\mathrm{in}}}_{\text{3.7 NITO}}\ }
$$
其中：
- $\mathbf u_d=[\mathbf u_{f,d};\mathbf u_{\tau,d}]$ 為 3.3 投影後的目標力旋量；
- $\mathbf f_i^{(0)}=\mathbf u_{f,d}/N$，力已精確達成且不產生力矩；
- $\mathbf f_c^{(k)}=M_\varepsilon^\dagger[\mathbf 0;\mathbf u_{\tau,d}]$ 為 TWA 第 $k$ 步的方向（$\mathcal N_\varepsilon$ 為當時未飽和的推力器），$d_k$ 取到某顆推力器碰到 $\mathcal U_{f,i}$ 邊界為止；
- $\mathbf f_\Delta^{(l)}=N_{f,\varepsilon}(M_\tau N_{f,\varepsilon})^\dagger(\mathbf u_{\tau,d}-M_\tau\mathbf f)$ 為 PTE 第 $l$ 步的方向，只在剩餘推力器的力零空間中補力矩；
- $\beta=\tfrac{F_z}{4}\tan\gamma-\tfrac14\langle\hat{\mathbf n}_{\mathrm{in}},\mathbf f\rangle$，$k\in[0,1]$ 由推力與萬向架上限決定。

整體滿足
$$
M\mathbf f=\begin{bmatrix}\mathbf u_{f,d}\\ s\,\mathbf u_{\tau,d}\end{bmatrix},\qquad
s=c+c_\tau=\sum_k d_k+\sum_l d'_l\in[0,1],\qquad
\mathbf f_i\in\mathcal U_{f,i}\ \ \forall i,
$$
即力精確達成、力矩方向不變只縮放；NITO 項屬於 $\mathcal N(M)$，不影響上式；每一步皆取最大可行步長，故推力器始終在可達集合內。

**無飽和時的閉式解。** 若 $\mathbf u_d$ 可達且四顆推力器皆未飽和，TWA 一步即達 $c=1$，PTE 不執行，$\mathbf f_c=M^\dagger[\mathbf 0;\mathbf u_{\tau,d}]$，故
$$
\mathbf f=M^\dagger\mathbf u_d+k\beta\,\hat{\mathbf n}_{\mathrm{in}} .
$$
以 3.1 的正交模態展開（$(\tau_x,\tau_y,\tau_z)=\mathbf u_{\tau,d}$，$\rho=l_x^2+l_y^2$）：
$$
\mathbf f=\underbrace{\tfrac14\big(u_{f,x}\mathbf t_x+u_{f,y}\mathbf t_y+u_{f,z}\mathbf t_z\big)}_{\text{力：}\mathbf t\text{ 模態}}
+\underbrace{\tfrac{\tau_x}{4l_y}\mathbf m_x-\tfrac{\tau_y}{4l_x}\mathbf m_y+\tfrac{\tau_z}{4\rho}\mathbf m_z}_{\text{力矩：}\mathbf m\text{ 模態}}
+\underbrace{k\beta\,\hat{\mathbf n}_{\mathrm{in}}}_{\text{內傾：}\mathcal N(M)},
$$
三部分互相正交，分別只影響力、只影響力矩、兩者皆不影響。

**有飽和時：偽逆解加上 TWA 與 PTE 的修正。** 上式中的 TWA 只走了一步：第一步的方向 $\mathbf f_c^{(1)}=M^\dagger[\mathbf 0;\mathbf u_{\tau,d}]$ 可走滿 $d_1=1$，且 $\mathbf f^{(0)}=M^\dagger[\mathbf u_{f,d};\mathbf 0]$（對稱機架下即平分），兩者合起來就是 $M^\dagger\mathbf u_d$。若 $M^\dagger\mathbf u_d$ 會使某顆推力器超出 $\mathcal U_{f,i}$，第一步在該推力器碰到邊界時停下（$d_1<1$），將其移除後以剩餘推力器繼續：
$$
\mathbf f=\mathbf f^{(0)}
+\underbrace{d_1\,M^\dagger[\mathbf 0;\mathbf u_{\tau,d}]}_{\text{TWA 第 1 步（截短）}}
+\underbrace{\sum_{k\ge2}d_k\,M_{\varepsilon_k}^\dagger[\mathbf 0;\mathbf u_{\tau,d}]}_{\text{TWA 後續步（推力器變少）}}
+\underbrace{\sum_l d'_l\,\mathbf f_\Delta^{(l)}}_{\text{PTE}}
+k\beta\,\hat{\mathbf n}_{\mathrm{in}} .
$$
等價地寫成偽逆解加上修正：
$$
\boxed{\ \mathbf f=M^\dagger\mathbf u_d
\ \underbrace{-\,(1-d_1)\,M^\dagger[\mathbf 0;\mathbf u_{\tau,d}]}_{\text{第 1 步未走完的部分}}
\ \underbrace{+\sum_{k\ge2}d_k\,\mathbf f_c^{(k)}}_{\text{TWA 修正}}
\ \underbrace{+\sum_l d'_l\,\mathbf f_\Delta^{(l)}}_{\text{PTE 修正}}
\ +\,k\beta\,\hat{\mathbf n}_{\mathrm{in}}\ }
$$
即先扣掉 $M^\dagger$ 解中做不到的部分，再以未飽和的推力器（TWA）與力零空間（PTE）盡量補回。無飽和時 $d_1=1$、後兩個修正項為零，退化為上面的閉式解。補完後
$$
M\mathbf f=\begin{bmatrix}\mathbf u_{f,d}\\ (c+c_\tau)\,\mathbf u_{\tau,d}\end{bmatrix},\qquad c=\sum_k d_k,\quad c_\tau=\sum_l d'_l :
$$
若補得回來（$c+c_\tau=1$），力旋量仍等於 $\mathbf u_d$，只是推力分配與 $M^\dagger\mathbf u_d$ 不同（飽和的推力器停在邊界）；若補不回來（$c+c_\tau<1$），力仍精確，力矩方向不變、只縮放。一旦有推力器被移除，$M_\varepsilon^\dagger$ 與 $N_{f,\varepsilon}$ 只以剩餘推力器計算，修正項不再是 $\mathbf m$ 模態的組合。上述關係正是 Proposition 1 與 Lemma 1 所用的性質。

**兩種層級的飽和。** (i) 力的層級（3.3 投影）：要求的力超出 $\tilde{\mathcal U}_f$ 時先投影為 $\mathbf u_{f,d}$；力矩不預先縮放。(ii) 推力器層級（TWA、PTE）：$M^\dagger\mathbf u_d$ 會使個別推力器越界時，才出現上述修正項；力矩超出以力為條件的 AMS 時，也是在這一層以 $s<1$ 沿原方向縮放（$s\ge\lambda_A$，見 3.3）。

最後由 3.8 將每個 $\mathbf f_i$ 轉為推力 $T_i$ 與萬向架角度 $\eta_{x,i},\eta_{y,i}$。
