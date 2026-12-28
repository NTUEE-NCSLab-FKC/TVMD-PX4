# Null-space Inward-Tilt Optimization（NITO）與零空間模態展示：實作規劃

> 狀態：**規劃文件，韌體尚未修改**。以後要實作時依本文件第 4～6 節修改 `ControlAllocationEBRCA`。
> 對應論文：3.1 擬反矩陣與零空間、3.7 Null-space Inward-Tilt Optimization。
> 適用機體：4 個模組、對稱矩形排列（$x_i=\pm l_x$、$y_i=\pm l_y$）、$\psi_i=0$、$z_i=0$、不計反扭矩（$k_m=0$）。

---

## 1. 零空間基底 $N_M$

推力器順序 1–4 = FL、FR、RL、RR（FLU），$\mathbf f=[\mathbf f_1;\dots;\mathbf f_4]\in\mathbb R^{12}$。定義符號向量

$$
\mathbf s_x=\begin{bmatrix}1\\1\\-1\\-1\end{bmatrix}(\operatorname{sgn}x_i),\qquad
\mathbf s_y=\begin{bmatrix}1\\-1\\1\\-1\end{bmatrix}(\operatorname{sgn}y_i),\qquad
\mathbf s_{xy}=\mathbf s_x\circ\mathbf s_y=\begin{bmatrix}1\\-1\\-1\\1\end{bmatrix}.
$$

$\{\mathbf 1_4,\mathbf s_x,\mathbf s_y,\mathbf s_{xy}\}$ 是 4 階 Hadamard 矩陣的欄，彼此正交。因 $M_f=\mathbf 1_4^\top\otimes I_3$，零空間的正交基底為

$$
N_M=\big[\mathbf s_x\otimes\mathbf e_1,\ \mathbf s_{xy}\otimes\mathbf e_1,\ \mathbf s_y\otimes\mathbf e_2,\ \mathbf s_{xy}\otimes\mathbf e_2,\ \mathbf s_{xy}\otimes\mathbf e_3,\ \mathbf n_6\big],\qquad
\mathbf n_6=l_x\mathbf s_y\otimes\mathbf e_1+l_y\mathbf s_x\otimes\mathbf e_2 ,
$$

$$
MN_M=\mathbf 0,\qquad N_M^\top N_M=\mathrm{diag}(4,4,4,4,4,4\rho),\qquad \rho=l_x^2+l_y^2 .
$$

| 基底 | 英文名稱 | 物理意義 | 舵機動作 |
|---|---|---|---|
| $\mathbf n_1$ | Longitudinal extension | 前後對稱拉伸 | $\eta_y=+\gamma s_x$ |
| $\mathbf n_2$ | Differential longitudinal loading | 左右兩側的前後差動拉伸 | $\eta_y=+\gamma s_{xy}$ |
| $\mathbf n_3$ | Lateral extension | 左右對稱拉伸 | $\eta_x=-\gamma s_y$ |
| $\mathbf n_4$ | Differential lateral loading | 前後兩排的左右差動拉伸 | $\eta_x=-\gamma s_{xy}$ |
| $\mathbf n_5$ | Diagonal vertical redistribution | 對角垂直推力重新分配 | 舵機不動 |
| $\mathbf n_6$ | Differential radial loading | 對角徑向拉伸與壓縮 | 沿 $s_{xy}\mathbf r_i$ 傾斜 |

## 2. 正規化模態與統一更新公式

把每個模態正規化成「每個區塊的水平分量為單位向量」：

$$
\hat{\mathbf n}_1=\mathbf n_1,\quad \hat{\mathbf n}_2=\mathbf n_2,\quad \hat{\mathbf n}_3=\mathbf n_3,\quad \hat{\mathbf n}_4=\mathbf n_4,\quad
\hat{\mathbf n}_6=\tfrac1r\mathbf n_6,\quad
\hat{\mathbf n}_{\rm in}=-\tfrac1r\big(l_x\mathbf n_1+l_y\mathbf n_3\big),\qquad r=\sqrt{l_x^2+l_y^2},
$$

全部滿足 $\|\hat{\mathbf n}\|^2=4$、$M\hat{\mathbf n}=\mathbf 0$。注意：**均勻內傾 $\hat{\mathbf n}_{\rm in}$ 是 $\mathbf n_1$ 與 $\mathbf n_3$ 的組合，不是 $\mathbf n_6$。**

論文 3.7 的係數公式可直接套用於任何模態 $\hat{\mathbf n}$ 與目標傾角 $\gamma$：

$$
\beta=\frac{F_z}{4}\tan\gamma-\frac14\langle\hat{\mathbf n},\mathbf f\rangle,\qquad F_z=\sum_i f_{z,i},
$$

$$
k=\min\Big(\max\{d\ge0:\ \mathbf f_i+d\,\beta\,\hat{\mathbf n}_i\in\mathcal U_{f,i},\ \forall i\},\ 1\Big),\qquad
\mathbf f\leftarrow\mathbf f+k\,\beta\,\hat{\mathbf n}.
$$

- NITO：$\hat{\mathbf n}=\hat{\mathbf n}_{\rm in}$，$\gamma=\gamma_{\rm in}$（`CA_NITO_ANG`）。
- 模態展示：$\hat{\mathbf n}=\hat{\mathbf n}_k$，$\gamma$ = `CA_NS_ANG`。
- $\beta$ 對所有模組共用，所以只有各模組 $f_{z,i}$ 相同（懸停）時每個模組剛好達到 $\gamma$；有力矩時略有差異。

## 3. 現行韌體做法與問題

現行 `ControlAllocationEBRCA::calcualte_bundled_pseudo_inverse()` 的 PTE 區段：

1. `design_inward_tilt_pte()`：每個模組設 $\eta_x,\eta_y$ 各 15° 的內傾目標 $\mathbf d$。
2. `solve_pte_with_projection_scaling()`：每週期計算 $M^\dagger=M^\top(MM^\top+10^{-4}I)^{-1}$，投影 $\mathbf v=(\mathbf d-\mathbf f)-M^\dagger M(\mathbf d-\mathbf f)$，再用 RayStep 縮放，最後檢查 wrench error < 1e-3。

問題：

| 項目 | 說明 |
|---|---|
| 計算量 | 每週期反一個 6×6 矩陣 |
| 精確度 | Tikhonov 正則化讓投影有小誤差（約 1e-4） |
| 和論文不一致 | 韌體是兩軸各 15°，等效徑向傾角 $\arctan(\sqrt2\tan15^\circ)\approx20.8^\circ$；論文 3.7 是徑向 $\hat{\mathbf n}_{\rm in}$ |
| **上下限檢查漏洞** | `calc_saturated_agent_id()` 只檢查 `active_agents`；TWA 中已飽和的模組被設為 inactive，NITO 時不會被檢查，內傾可能把它們推出上下限 |

## 4. 修改計畫（依檔案）

### 4.1 `src/modules/control_allocator/module.yaml`

新增（放在 `CA_MD${i}_Y_GR` 之後）：

```yaml
CA_NITO_ANG:
    description:
        short: Null-space inward tilt angle
        long: Radial inward tilt gamma_in of each thrust vector (Sec. 3.7). 0 disables NITO.
    type: float
    unit: deg
    decimal: 1
    min: 0
    max: 25
    default: 20.8      # same radial tilt as the current 15 deg per axis
CA_NS_MODE:            # 0 off; 1,2,3,4,6 = n1..n6 (n5 not supported)
    type: enum
    default: 0
CA_NS_ANG:             # test tilt gamma (deg), sign: + extension / FL-RR outward
    type: float
    min: -25
    max: 25
    default: 10
CA_NS_RATE:            # ramp rate (deg/s)
    type: float
    min: 1
    max: 60
    default: 10
```

### 4.2 `ControlAllocationEBRCA.hpp`

| 新增 | 用途 |
|---|---|
| `#include <parameters/param.h>`、`<drivers/drv_hrt.h>`、`<uORB/topics/debug_vect.h>`、`<string.h>` | 參數、時間、記錄 |
| `void updateParameters() override;` | 讀取 `CA_NITO_ANG`、`CA_NS_*` |
| `void setEffectivenessMatrix(...) override;` | 有效矩陣更新時重建基底 |
| `PseudoForceVector _nhat[7]; bool _nhat_valid;` | 索引 0 = $\hat{\mathbf n}_{\rm in}$，1–4、6 = 模態 |
| `void module_geometry(uint8_t i, float &px, float &py, float &psi) const;` | 由 `_eff` 取模組位置與安裝角（同 `design_inward_tilt_pte` 的做法） |
| `void build_nullspace_basis();` | 建立並驗證 $\hat{\mathbf n}$ |
| `float apply_nullspace_mode(const PseudoForceVector &nh, float gamma_deg);` | 第 2 節的閉式更新，回傳 $k$ |
| `void update_nullspace_test();` | 斜坡與模式切換（第 5 節） |
| 參數 handle 與狀態：`_nito_ang`、`_ns_mode_req`、`_ns_ang_req`、`_ns_rate`、`_ns_mode_active`、`_ns_ang_cur`、`_nito_w`、`_ns_last_t`、`_ns_last_pub`、`_ns_k` | |
| `uORB::Publication<debug_vect_s> _ns_debug_pub{ORB_ID(debug_vect)};` | 記錄 `ns_test` |

保留 `design_inward_tilt_pte()`、`solve_pte_with_projection_scaling()` 作為 `_nhat_valid == false`（非對稱機架）時的退路。

### 4.3 `ControlAllocationEBRCA.cpp`

**(a) 建構子 / `updateParameters()`**：`param_find("CA_NITO_ANG")`、`"CA_NS_MODE"`、`"CA_NS_ANG"`、`"CA_NS_RATE"`，於 `updateParameters()` 中 `param_get`。

**(b) `setEffectivenessMatrix()`**：先呼叫 `ControlAllocationModularBundled::setEffectivenessMatrix(...)`，再 `build_nullspace_basis()`。

**(c) `build_nullspace_basis()`**

```cpp
for (uint8_t i = 0; i < NUM_MODULES; i++) {
    float px, py, psi;
    module_geometry(i, px, py, psi);
    const float sx = (px >= 0.f) ? 1.f : -1.f, sy = (py >= 0.f) ? 1.f : -1.f, sxy = sx * sy;
    const float r = sqrtf(px * px + py * py);
    // body-frame lateral part of block i for each mode
    const float lat[7][2] = {
        {-px / r, -py / r},         // 0: inward (NITO)
        {sx, 0.f}, {sxy, 0.f},      // 1: n1, 2: n2
        {0.f, sy}, {0.f, sxy},      // 3: n3, 4: n4
        {0.f, 0.f},                 // 5: unused
        {sxy * px / r, sxy * py / r} // 6: n6 / r
    };
    const float c = cosf(psi), s = sinf(psi);
    for (int m = 0; m < 7; m++) {   // body -> thruster frame
        _nhat[m](3*i + 0) =  c * lat[m][0] + s * lat[m][1];
        _nhat[m](3*i + 1) = -s * lat[m][0] + c * lat[m][1];
        _nhat[m](3*i + 2) = 0.f;
    }
}
_nhat_valid = true;
for (int m : {0, 1, 2, 3, 4, 6}) {
    const ControlVector u = _eff * _nhat[m];
    if (u.norm() > 1e-4f) { _nhat_valid = false; }   // not a symmetric rectangle -> fallback
}
```

**(d) `apply_nullspace_mode()`**

```cpp
float ControlAllocationEBRCA::apply_nullspace_mode(const PseudoForceVector &nh, float gamma_deg)
{
    float Fz = 0.f;
    for (uint8_t i = 0; i < NUM_MODULES; i++) { Fz += _f(3*i + 2); }
    const float beta = 0.25f * Fz * tanf(gamma_deg * M_PI_F / 180.f) - 0.25f * nh.dot(_f);

    // RayStep over ALL modules (fix: saturated modules are inactive after TWA)
    const ActiveAgent saved = active_agents;
    active_agents = ~0;
    int8_t sat = -1;
    const float d = calc_saturated_agent_id(sat, _f, _f + beta * nh);
    active_agents = saved;

    const float k = fminf(fmaxf(d, 0.f), 1.f);
    _f += k * beta * nh;
    return k;
}
```

**(e) PTE 區段**（取代「設計目標 → `solve_pte_with_projection_scaling`」）

```cpp
update_nullspace_test();
_ns_k = 0.f;
if (full_rank && (c >= 0.f)) {
    const bool test = (_ns_mode_active != 0) && (fabsf(_ns_ang_cur) > 1e-3f);
    if (_nhat_valid) {
        const PseudoForceVector &nh = test ? _nhat[_ns_mode_active] : _nhat[0];
        const float gamma = test ? _ns_ang_cur : _nito_ang * _nito_w;
        _ns_k = apply_nullspace_mode(nh, gamma);
        _meta_data.increment[NUM_MODULES - 1] = _ns_k;
    } else {
        // fallback: existing design_inward_tilt_pte() + solve_pte_with_projection_scaling()
    }
}
```

**(f) 記錄**：20 Hz 發布 `debug_vect`，名稱 `ns_test`，`x` = 目前模態、`y` = 目前角度 (deg)、`z` = $k$。

## 5. 模態展示的斜坡與切換（`update_nullspace_test()`）

目的：進出測試都平順，不讓舵機或推力跳動。

1. 要求測試（`CA_NS_MODE` ≠ 0）時，NITO 權重 $w$ 以 `rate / max(CA_NITO_ANG, 1)` 從 1 降到 0。
2. 角度為 0 且 $w=0$ 時才鎖定新模態。
3. 測試角度以 `CA_NS_RATE` 斜坡到 `CA_NS_ANG`；換模態時先回到 0 再轉到新模態。
4. 結束（`CA_NS_MODE` = 0）時角度先回到 0，之後 $w$ 才淡入回 1。

```cpp
dt = clamp((now - last) * 1e-6, 0, 0.05);
req = (mode in {1,2,3,4,6}) ? mode : 0;
if (req != 0)           w = slew(w, 0, rate / max(nito_ang, 1) * dt);
else if (ang_cur == 0)  w = slew(w, 1, rate / max(nito_ang, 1) * dt);
if (ang_cur == 0)       mode_active = (req != 0 && w <= 0) ? req : 0;
ang_target = (req != 0 && req == mode_active) ? clamp(CA_NS_ANG, -25, 25) : 0;
ang_cur = slew(ang_cur, ang_target, rate * dt);
```

## 6. 預期結果（懸停，$f_z$ = 4.9 N，$\gamma$ = 20°）

已用 Python 驗證 $\|M\mathbf v\|=0$，投影前後無差別。

| 模態 | M0 / M1 / M2 / M3（FL / FR / RL / RR） | 推力 |
|---|---|---|
| n1 | $\eta_y$ = +20 / +20 / −20 / −20 | 4.90 → 5.22 N（$1/\cos\gamma$） |
| n2 | $\eta_y$ = +20 / −20 / −20 / +20 | 5.22 N |
| n3 | $\eta_x$ = −20 / +20 / −20 / +20 | 5.22 N |
| n4 | $\eta_x$ = −20 / +20 / +20 / −20 | 5.22 N |
| n6 | 兩軸各約 ±14° | 5.22 N |

行為差異（改寫前後）：

| 項目 | 現行 | 改寫後 |
|---|---|---|
| 內傾方向 | 兩軸各 15°（等效徑向約 20.8°） | 徑向 $\gamma_{\rm in}$ = `CA_NITO_ANG`（預設 20.8°） |
| 力旋量誤差 | 約 1e-4 | 0 |
| 每週期計算 | 反 6×6 矩陣 | 約 12 個乘加 |
| 已飽和模組的上下限 | 不檢查 | 檢查 |
| 非對稱機架 | 通用 | 自動退回通用投影 |

## 7. 測試方法

### 方法 A：地面展示（不改韌體，角度精確）

- 未解鎖時用 `MAV_CMD_ACTUATOR_TEST`（QGC Actuator Testing）直接設定 8 個舵機輸出，命令 $u=\eta/30^\circ$。
- 只能拆槳或馬達不轉時做；用於確認方向、拍照錄影。

### 方法 B：懸停時偏移舵機中心（不改韌體，一階近似）

- 飛行中把 `PWM_AUX_MINx`、`PWM_AUX_MAXx` 同時平移 $\Delta$ µs，各通道依零空間符號分配。懸停時 $\delta\mathbf f_i\approx T\,\delta\eta$ 沿零空間方向，一階近似下力旋量不變。
- 換算：x 舵機約 12.7 µs/deg（35.5°/u），y 舵機約 13.7 µs/deg（32.8°/u）；方向依分配器 $\eta$ 的正負號與 `PWM_AUX_REV`。
- 限制：分配器不知道偏移、不補償 $f_z$（10° 時少約 1.5%）、不檢查上下限、NITO 仍疊加。
- 安全：小步階（每 50 ms 改 2 µs）、開始時把原 MIN/MAX 存檔、結束/中止/Ctrl+C 一定還原、偏移限制 ±10°。

### 方法 C：韌體測試模式（本文件第 4～5 節，精確）

懸停腳本流程（pymavlink，風格同 `pfa_sin_path.py`）：

1. `CA_NS_MODE` = 0、設定 `CA_NS_RATE`。
2. 串流位置 setpoint → OFFBOARD → 解鎖 → 1 m 懸停 → 水平懸停 5 s 作為基準。
3. 依序設定 `CA_NS_ANG`、`CA_NS_MODE`，等待斜坡時間後維持 `hold` 秒；換模態時韌體會先回到 0。
4. 結束：`CA_NS_MODE` = 0，等待角度回 0 與 NITO 淡入，再降落。

安全設計：

- 以 20 Hz 持續送 setpoint；參數用非阻塞方式設定（PX4 的 INT32 參數用 bytewise 編碼：`struct.unpack('<f', struct.pack('<i', v))`）。
- 傾角 > 15° 或水平偏移 > 0.3 m → `CA_NS_MODE` = 0 並降落；Ctrl+C 同樣處理。
- `--no-fly`：只依序設參數（地面拆槳或 SITL 檢查舵機方向）。

## 8. 實作後的驗證清單

1. SITL：`CA_NS_MODE` 依序 1、2、3、4、6，檢查 `ns_test` 記錄與舵機角符合第 6 節的表。
2. 地面拆槳解鎖：確認實際舵機方向。
3. 實機懸停從 ±10° 開始，觀察位置漂移與姿態。理想情況下機體不動；殘留的漂移可用來估計舵機標定誤差（x 舵機實際約為計算值的 1.18 倍、各模組 34.9～36.3°/u 的差異）。
4. NITO：比較 `CA_NITO_ANG` = 20.8° 與現行版本的懸停資料，應無差異；再測 15°（照論文）。
5. 確認已飽和模組在 NITO 步驟中不會被推出上下限（第 3 節的漏洞已修正）。
