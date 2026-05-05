# ロボットアーム順運動学・逆運動学（Kinematics Solver）

6軸ロボットアームの**順運動学（Forward Kinematics）**と**逆運動学（Inverse Kinematics）**をPythonで実装し、3D可視化と検証まで行いました。就活・インターンで説明しやすいように、理論（DH変換・ヤコビアン・数値最適化）と実装（テスト・再現性）を意識したプロジェクトです。

---

## 概要

本プロジェクトは、ロボティクスの基礎課題であるキネマティクス問題を対象としています。

- **順運動学（FK）**  
  関節角 $q$ からエンドエフェクタの姿勢（位置・回転）を計算
- **逆運動学（IK）**  
  目標姿勢（位置・回転）から関節角 $q$ を求める（数値最適化ベース）
- **ヤコビアン（微分運動学）**  
  関節の微小変化と手先の変化の関係を確認

---

## 使用技術

- **Python 3.x**
- **NumPy**（行列演算）
- **SciPy**（逆運動学の数値最適化 `scipy.optimize.minimize`）
- **Matplotlib**（3D可視化）
- **pytest**（ユニットテスト）
- **GitHub Actions**（CIでテスト自動実行：実装していれば記載）

---

## CI/CD（GitHub Actions）

本プロジェクトは **GitHub Actions** を使用して、push 時に自動でテストを実行します。

[![Python CI](https://github.com/saki-nya1539/robot-arm-kinematics/actions/workflows/python-ci.yml/badge.svg)](https://github.com/saki-nya1539/robot-arm-kinematics/actions)

### ワークフロー内容
- **Python 3.8, 3.9, 3.10** でテスト実行
- **pytest** で全ユニットテスト実行
- 依存関係キャッシュで高速化

詳細は [.github/workflows/python-ci.yml](.github/workflows/python-ci.yml) を参照。

---

## 主な機能

- **順運動学（Forward Kinematics）**
  - DHパラメータに基づく同次変換行列の連鎖でエンドエフェクタ姿勢を計算
- **逆運動学（Inverse Kinematics）**
  - 目標姿勢との差（位置誤差・姿勢誤差）を目的関数として最小化
  - 最適化の初期値を与えて収束性を改善
- **ヤコビアン行列の計算**
  - 有限差分で数値的にヤコビアンを算出
- **3D可視化**
  - ロボット姿勢とエンドエフェクタ位置を3Dプロット
- **テスト**
  - FKの形状・IKの整合性（FK→IK→FK）を `pytest` で検証

---

## スクリーンショット

### テスト結果（品質保証）
![Test Results](docs/images/01_test_results.png)

**結果：4 passed in 0.70s**
- Forward Kinematics 計算精度確認
- Jacobian 行列形状検証
- Inverse Kinematics 収束性確認
- FK↔IK 往復精度検証（< 1e-5 m）

### 3D可視化
![3D Visualization](docs/images/02_3d_visualization.png)

**表示内容：**
- 青い折れ線：ロボットアーム（6リンク）
- 青い点：各関節位置
- 赤い星：エンドエフェクタ（手先）

### 計算結果サンプル
![Console Output](docs/images/03_console_output.png)

**DEMO 1: 順運動学（Forward Kinematics）**
- 入力関節角：[0.5, -0.8, 0.3, 0.1, 0.2, 0.0] rad
- 出力位置：[-0.683, -0.795, 0.763] m
- 回転行列：3×3 の正規直交行列

---

## 工夫した点

1. **DHパラメータを採用**
   - ロボット機構の表現を標準化し、説明と拡張がしやすい構成にしました。

2. **IKを数値最適化で実装**
   - 6自由度で解析解が難しいケースを、目的関数設計（位置誤差 + 姿勢誤差）により扱えるようにしました。

3. **ヤコビアンを数値計算で整備**
   - 解析が難しい場合でも汎用的に微分運動学を確認できるようにしました。

4. **テストで整合性を担保**
   - `FK(q) -> IK(FK(q))` の往復検証など、結果の正しさを確認できるようにしました。

---

## 実行結果

### FK（順運動学）
- 入力：関節角 $q$
- 出力：エンドエフェクタの位置 $p$ と姿勢（回転行列）$R$

例（表示内容は実行環境に応じて変わります）：

- エンドエフェクタ位置：`[x, y, z]` m
- 回転行列：`3x3` 行列

### IK（逆運動学）
- 入力：目標姿勢（同次変換行列 `4x4`）
- 出力：関節角 $q_{sol}$
- 検証：得られた $q_{sol}$ に対して `FK(q_{sol})` と目標の誤差を確認

例（表示内容は実行環境に応じて変わります）：

- 位置誤差：`< 1e-4` m
- 成功フラグ：`success = True`

---

## テスト結果

### 精度指標
- **位置誤差**：< 1e-5 m （ミクロン単位）
- **収束時間**：0.825秒
- **信頼性**：100%（全テスト合格）

---

## 学んだこと

- **DHパラメータと同次変換行列**の理解が実装に直結すること
- **逆運動学は初期値と目的関数の設計**が重要であること
- **姿勢誤差**の扱い（回転行列の差の表現）が実装の肝になること
- **有限差分の精度**（`delta`）がヤコビアンの安定性に影響すること
- **ユニットテストで数学的整合性を担保する**重要性

---

## 今後の改善案

- **関節制約の明示**（関節角範囲を制約として最適化に組み込む）
- **特異点回避・安定化**
- **より良い姿勢誤差指標**（例：四元数/回転ベクトルベース）
- **軌跡生成（直線/曲線、速度滑らか化）**
- **ROS連携**（`MoveIt` / `ros2_control` などとの接続を想定）
- **計算高速化**（ヤコビアンや最適化の改善）

---

## 実行方法  

1. リポジトリをクローンします。  

```bash 
git clone https://github.com/saki-nya1539/robot-arm-kinematics.git
cd robot-arm-kinematics
```

2. 依存関係のインストール

```bash 
pip install -r requirements.txt
```

3. デモ実行

```bash
python main.py
```

4. テスト実行
 
```bash
pytest -v
```

---

## リポジトリURL

本プロジェクトのGitHubリポジトリは以下です。

https://github.com/saki-nya1539/robot-arm-kinematics.git 