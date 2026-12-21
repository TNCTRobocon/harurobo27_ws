# shoot_belt

ROS 2パッケージです。CAN送受信とシーケンスを3ノードに分離し、ジョイスティック入力用のテストAction Clientを別ノードにしています。STM32側ファームウェア、hon26_can、ros2_socketcanのソースコードは変更していません。

## ノード構成

```text
Action / stop / emergency-stop
            |
            v
+----------------------------+
| shoot_belt_sequence        |
| Action、状態遷移、停止 |
+----------------------------+
        | command topic
        v
+----------------------------+        +---------------------------+
| shoot_belt_can_tx          |------->| /can_tx                   |
| command -> CAN frame       |        +---------------------------+
+----------------------------+                    |
                                                   v
                                              ros2_socketcan
                                                   |
                                                  CAN
                                                   |
+----------------------------+                    |
| shoot_belt_can_rx          |<-------| /can_rx                   |
| CAN frame -> feedback      |        +---------------------------+
+----------------------------+
        |
        v
typed feedback topics
        |
        +----> shoot_belt_sequence
```

### ノードと入出力

| ノード | 入力 | 出力 | 責務 |
|---|---|---|---|
| shoot_belt_sequence | Action、停止要求、フィードバック | 内部コマンド、受付状態 | シーケンス、状態遷移、原点初期化、安全処理 |
| shoot_belt_joy_test | /joy、/shoot_belt/operation_state | /shoot_belt/execute Action | ボタン入力の立ち上がり検出とAction送信 |
| shoot_belt_can_rx | /can_rx | 位置、速度、モード、フィードバック異常 | CAN受信フレームの検証とデコード |
| shoot_belt_can_tx | 内部コマンド | /can_tx | コマンドをCANフレームへ変換して送信トピックへ出力 |

## トピック

| トピック | 型 | 用途 |
|---|---|---|
| /can_tx | can_msgs/msg/Frame | 送信するCANフレーム |
| /can_rx | can_msgs/msg/Frame | 受信するCANフレーム |
| /shoot_belt/can_tx_command | shoot_belt/msg/ShootBeltCommand | シーケンスからCAN TXノードへの順序付きコマンド |
| /shoot_belt/feedback/position | std_msgs/msg/Float32 | 現在位置 (符号付き mm) |
| /shoot_belt/feedback/velocity | std_msgs/msg/Float32 | モーター速度 (rad/s) |
| /shoot_belt/feedback/control_mode | std_msgs/msg/UInt8 | 現在の制御モード |
| /shoot_belt/feedback/fault | std_msgs/msg/String | CAN RX側で発見した不正フィードバックやCANエラーフレーム |
| /shoot_belt/operation_state | std_msgs/msg/UInt8 | 0=ERROR、1=RUNNING、2=READY、3=CANCELLED、4=RESETTING、5=RESET_FAILED、6=RESET_REQUIRED。100 ms周期、transient-local |
| /shoot_belt/target_distance_state | std_msgs/msg/Float64 | 現在の目標距離設定値 [m]。transient-local |
| /joy | sensor_msgs/msg/Joy | joy_nodeから受信するジョイスティック入力 |
| /shoot_belt/stop | std_msgs/msg/Empty | 専用停止要求。ブレーキモード3と0 Aを指令 |
| /shoot_belt/emergency_stop | std_msgs/msg/Bool | 非常停止状態入力。trueで停止、falseで入力解除。解除後も異常ラッチは維持 |
| /shoot_belt/execute | sequence_interfaces/action/Sequence | シーケンス |

内部コマンドは単一トピックで送るため、モード・位置・電流の指令順序を維持します。

## サービス

| サービス | 型 | 用途 |
|---|---|---|
| /shoot_belt/manual_current | shoot_belt/srv/ManualCurrent | 次回のアクションに使用する電流設定値の変更（モーター指令は送らない） |
| /shoot_belt/target_distance | shoot_belt/srv/TargetDistance | 次回のアクションに使用する目標距離の設定・増減（モーター指令は送らない） |
| /shoot_belt/distance_model_correction | shoot_belt/srv/DistanceModelCorrection | 校正モデルの全平均距離を1ステップ分だけ加算・減算 |
| /shoot_belt/reset_origin | std_srvs/srv/Trigger | RESET_REQUIRED/CANCELLED/ERROR/RESET_FAILEDから手動原点初期化を実行 |

## 電流設定 GUI

target_guiの /shoot_belt/manual_current サービスは、アクションに使用する電流設定値を更新するだけです。「高」「中」「低」ボタンはmanual_bucket_1_current_a、manual_bucket_2_current_a、manual_bucket_3_current_a、「移動」ボタンはmanual_move_current_a（shoot_belt/config/shoot_belt.yaml）の固定電流を設定します。固定プリセット選択後のUP[A]/DOWN[A]は従来どおり電流を直接増減します。距離モデル使用中のUP[A]/DOWN[A]は、補間で得た基準電流に対する手動補正量を増減します。このサービスは制御モードを切り替えず、電流指令やCANフレームを送信しません。

現在の電流設定値は /shoot_belt/manual_current_state (std_msgs/msg/Float32) で通知します。Actionを受理した時点の電流設定値と目標距離をそのアクション中は固定し、アクション中にGUIで変更した値は次回以降のアクションに使用します。

目標距離は /shoot_belt/target_distance (shoot_belt/srv/TargetDistance) で設定し、現在値を /shoot_belt/target_distance_state (std_msgs/msg/Float64, transient-local) で通知します。初期値3.0 m、設定上限1.0～8.0 m、増減幅0.05 mです。距離設定が成功すると、校正モデルから基準電流を補間し、UP[A]/DOWN[A]の補正量を加えた電流を次回Action用の設定値にします。補間範囲外のSETは拒否し、INCREASE/DECREASEは校正距離範囲とYAML設定範囲の共通範囲に制限します。校正範囲外への外挿は行いません。距離設定後は距離モデルモードに戻り、固定プリセットを押すと固定電流モードになります。

### 距離→電流校正モデル

shoot_belt_sequence起動時に distance_model_summary_csv で指定したCSVを一度読み込み、distance_model_experiment_date と一致する日付の行だけを使います。`command_current_a` を指示電流、`distance_m` を測定距離として扱い、空欄・0以下・非有限値は除外します。`initial_current_a` は校正電流には使用しません。

`distance_model_half_amp_filter_enabled` をtrueにすると、指示電流が0.5 A刻み（例: 10.0、10.5、11.0 A）の測定サンプルだけを使用します。判定は最も近い0.5 A刻みとの差が1.0e-6 A以内であることとし、採用した値はその刻みに正規化して集計します。falseの場合は従来どおり全指示電流を使用します。フィルターで除外した件数と選別後のサンプル数も起動ログに表示します。

同じ指示電流の測定距離について、中央値から distance_model_outlier_threshold_m [m] より大きく離れた値を外れ値として除外します。0.0を設定すると外れ値除外を無効にします。外れ値除外後のサンプル数が distance_model_min_samples_per_current 未満の指示電流は補間候補から外します。平均距離が指示電流の増加に対して単調増加する最初の区間だけを使用し、サンプル不足または単調性違反が現れた位置で区間を打ち切ります。区間の後ろにある点を再接続して補間することはありません。

補間方式は distance_model_interpolation_method で `linear` または `pchip` を選択します。デフォルトは形状保持型のPCHIPです。起動時に指示電流ごとの平均距離、外れ値除外後のサンプル数、除外数、モデル採否をターミナルへ表示し、最後に補間に使用可能な指示電流区間と対応する距離範囲を表示します。モデルを読み込めない場合、距離設定は拒否され、固定電流プリセットまたは手動電流設定を選択するまでActionを受け付けません。

距離モデルの「補正+m」「補正-m」は distance_model_correction_step_m [m] ずつ、読み込んだCSVから集計した全指示電流グループの有限な平均距離を一括で平行移動します。補正はメモリ上のモデルにのみ適用し、summary.csvは書き換えません。累積補正量はshoot_belt_sequenceの再起動時に0 mへ戻ります。距離モデルモード中は現在の目標距離に対する基準電流を再計算し、手動電流補正量を維持します。固定電流モード中は固定電流設定値を変更せず、補正後のモデルは次に距離モデルモードへ戻した際に使用します。補正によって平均距離が0以下になる場合や、距離モデルモード中の現在の目標距離が補正後の有効範囲から外れる場合は、校正モデル・電流設定値を変更せず要求を拒否します。実行中Actionは受付時に確定した設定値を引き続き使用します。

/shoot_belt/operation_state (std_msgs/msg/UInt8) はshoot_beltが一元管理し、100 ms周期で通知します。状態コードは0=ERROR、1=RUNNING、2=READY、3=CANCELLED、4=RESETTING、5=RESET_FAILED、6=RESET_REQUIREDです。READY以外ではAction Goalを受け付けません。Action正常終了時だけREADYに戻り、CANCEL/STOPではCANCELLED、非常停止・フィードバック異常・その他のAction失敗ではERRORになります。RESET_REQUIRED、CANCELLED、ERROR、RESET_FAILEDから手動RESETを要求でき、RESET処理中はRESETTINGを維持します。原点初期化と安全確認がすべて成功した場合だけREADY、失敗時はRESET_FAILEDになります。異常状態はフィードバックが回復しただけでは解除されず、手動RESETが必要です。

## ジョイスティックによるAction送信

shoot_belt_joy_testは /joy (sensor_msgs/msg/Joy) を購読します。buttons[0] の押下立ち上がり（0→1）を1回検出し、/shoot_belt/execute (sequence_interfaces/action/Sequence) にoperation=1 (OPERATION_FULL_CYCLE) のGoalを送信します。実機用のshoot_belt Action Serverを使用します。

送信前に /shoot_belt/operation_state が2=READYであることを確認します。ERROR、RUNNING、CANCELLED、RESETTING、RESET_FAILED、RESET_REQUIRED、状態未受信の場合は送信しません。初回Joyメッセージはボタン状態の初期化に使用するため、ボタンを押したまま起動した場合は、一度離してから押してください。Actionの応答待ち・実行中に追加のGoalは送りません。/shoot_belt/execute が起動していない場合も送信しません。

shoot_belt.launch.pyでテストクライアントも起動します。ジョイスティックドライバーは別ターミナルから起動してください。

ros2 run joy joy_node

## CANプロトコル

| ID | 方向 | 内容 | DLC / encoding |
|---|---|---|---|
| 0x100 | 送信 | 目標電流 A | 4 bytes, float32 little-endian |
| 0x110 | 送信 | 目標角速度 rad/s (符号付き) | 4 bytes, float32 little-endian |
| 0x120 | 送信 | 目標位置 mm (符号付き) | 4 bytes, float32 little-endian |
| 0x130 | 送信 | 制御モード (0=current, 1=velocity, 2=position, 3=brake) | 1 byte |
| 0x140 | 送信 | Action完了時・手動RESET時の原点リセット指令 (true = 現在位置を0 mmにリセット) | 1 byte, 0x01 |
| 0x210 | 受信 | モーター速度 [rad/s] | 4 bytes, float32 little-endian (要・基板仕様照合) |
| 0x220 | 受信 | 現在位置 mm (符号付き、直近の原点リセット基準) | 4 bytes, float32 little-endian |
| 0x230 | 受信 | 現在の制御モード | 1 byte |
| 0x231 | 受信 | モーター電流 [A] (符号付き) | 4 bytes, float32 little-endian |

## 原点初期化と通常シーケンス

ノード起動時は、まずRESET_REQUIREDのまま電流指令0 A・ブレーキモード3を送信します。CANフィードバックが新鮮であることとブレーキモードを確認した後、CAN ID 0x140へ原点リセット指令を送信し、位置フィードバックが0 mm付近で確認できない場合は設定間隔で再送しながら、リセット指令後の位置フィードバックが0 mm付近で安定したことを確認します。この起動時処理は現在位置の座標を0 mmに設定するだけであり、速度指令・位置目標指令・位置制御モードへの切り替えは行いません。確認完了後もREADYには遷移せず、RESET_REQUIREDのまま電流指令0 A・ブレーキモード3を維持し、手動RESETを待ちます。フィードバック異常や確認タイムアウトの場合もRESET_REQUIREDのままブレーキで待機し、手動RESETを必要とします。

/shoot_belt/reset_origin (std_srvs/srv/Trigger)から手動初期化を要求します。RESETは起動時の自動座標リセットが終了した後、RESET_REQUIRED、CANCELLED、ERROR、RESET_FAILEDから受け付け、Action実行中・非常停止中・RESET処理中は拒否します。現行target_guiは状態値6=RESET_REQUIREDに未対応のため、起動直後の状態からはGUIのRESETボタンではなくROS 2サービスを直接呼び出してください。コマンドは ros2 service call /shoot_belt/reset_origin std_srvs/srv/Trigger "{}" です。手動RESETとAction正常完了時は、従来どおり速度制御による原点復帰を実行します。原点リセット後はブレーキモード3のまま位置目標0 mmを先行送信し、その後位置制御モード2へ切り替えます。モード2のフィードバックと、切り替え要求後に受信した0 mm付近の位置フィードバックを確認して初期化成功とします。READY中は位置制御モード2で0 mmを保持し、Action開始時のみ電流制御モードへ切り替えます。起動直後の座標リセット中と異常・CANCEL・STOP・非常停止時は従来どおりブレーキモード3を使用します。

通常のActionでは、最初に位置・モードのフィードバックを確認し、電流制御モード0へ切り替えます。電流指令は shoot_current_initial_a から開始し、shoot_current_ramp_rate_a_per_sec [A/s] の傾きで shoot_current_a まで増加させます。目標値が初期値より小さい場合は目標値を初期指令値として使用します。開始位置からの移動距離が max_acceleration_distance_mm に達したら電流を0 Aに即時変更し、ブレーキモード3へ切り替えて0x210の速度フィードバックで停止を確認します。その後、以下の速度制御による原点復帰へ進みます。手動RESETでは加速を行わず、最初にブレーキモード3と0x210で停止を確認してから、同じ原点復帰へ進みます。

### 速度制御による原点復帰

max_acceleration_distance_mm を窓幅、origin_return_interval_mm を窓の間隔として、次の窓を作ります。

n * origin_return_interval_mm ～ n * origin_return_interval_mm + max_acceleration_distance_mm (n >= 0)

現在位置が窓の中ならその窓を選び、窓の間にいる場合は現在位置より先にある次の窓を選びます。origin_return_velocity_ramp_enabled が true の場合、正方向をプラスとして速度モード1で origin_return_initial_velocity_rad_s から開始し、origin_return_velocity_ramp_rate_rad_s2 [rad/s^2] の傾きで +origin_return_velocity_rad_s まで増速します。窓に到達した時点では、現在の速度指令値から同じ傾きで負方向へ反転し、0 rad/sを経由して -origin_return_velocity_rad_s まで変化します。既に窓内にいる場合は負方向の初期速度から開始します。false の場合は、従来どおり最初から正負それぞれの最終速度を指令し、反転も即時に行います。正方向の移動中に窓全体を通過した場合は、その位置から次の窓を選び直します。

負方向への復帰時だけ、origin_return_slow_zone_width_mm で指定した減速区間を適用します。各 n * origin_return_interval_mm ～ n * origin_return_interval_mm + origin_return_slow_zone_width_mm (n >= 0) の範囲内では、速度目標を -origin_return_slow_velocity_rad_s に切り替えます。区間外では従来の -origin_return_velocity_rad_s に戻します。区間への進入・退出時は origin_return_velocity_ramp_enabled と origin_return_velocity_ramp_rate_rad_s2 の既存設定をそのまま使用します。幅を 0.0 にすると減速区間は無効です。幅は0以上かつ origin_return_interval_mm 未満、減速速度は正数かつ通常速度以下に設定してください。減速区間の既定幅は0.0 mmとしているため、YAMLで正の値を設定した場合に有効になります。

逆方向へ実移動したことを位置フィードバックで確認した後、origin_return_detection_method で選択した方式により原点到達を判定します。position の場合は、直近 origin_return_position_stable_time_sec 秒間の位置サンプルの最大値と最小値の差が origin_return_position_tolerance_mm 以下になった時点で停止と判定します。origin_return_position_stable_time_sec を 0.0 に設定した場合は、連続する最新2点の位置差が origin_return_position_tolerance_mm 以下になった最初の時点で停止と判定します。current の場合は、CAN ID 0x231 の電流フィードバックの絶対値が origin_return_current_threshold_a 以上で origin_return_current_stable_time_sec 秒間連続した時点で停止と判定します。current方式で origin_return_current_stable_time_sec を 0.0 に設定すると、しきい値以上の電流フィードバックを最初に受信した時点で原点到達と判定します。これは電流の物理的な変化を直接検出するものではなく、CAN/ROS 2で受信した最初の該当サンプルを判定タイミングとします。position_and_current の場合は、位置安定条件と電流しきい値条件が同時に成立している場合だけ停止と判定します。位置サンプルで位置安定状態を更新し、電流サンプルで電流しきい値状態を更新するため、どちらかの条件が崩れた場合は複合判定も解除されます。位置フィードバックは feedback_timeout_sec、電流フィードバックは current_feedback_timeout_sec によって鮮度を監視し、古いサンプルを使った判定は行いません。current / position_and_current 方式では current_feedback_timeout_sec を超えて電流フィードバックが途絶えた場合も異常終了します。パラメータ未指定時のプログラム既定値は判定方式position、電流しきい値7.0 A、電流継続時間0.1 sです。逆方向への実移動確認には origin_reverse_motion_threshold_mm を使用します。

停止判定後は速度指令0 rad/sを送り、ブレーキモード3に切り替えます。CAN ID 0x210の速度フィードバックで停止を確認した後、CAN ID 0x140へ1を送信して原点をリセットします。リセット指令後はブレーキモード3を維持したまま、リセット後に受信した位置フィードバックが0 mm付近で安定することを確認します。その後、電流指令0 Aと目標位置0 mmを送信してから位置制御モード2へ切り替え、モードフィードバックおよび切り替え要求後に受信した0 mm付近の位置フィードバックを確認して完了します。Action正常終了時も手動RESET時も、この原点リセット処理を実施します。

正方向で窓へ到達するまでのタイムアウトは origin_approach_timeout_sec、逆方向で選択した原点到達判定が成立するまでのタイムアウトは origin_return_timeout_sec、原点リセット後の0 mm確認は origin_reset_timeout_sec で管理します。ブレーキ確認には従来の brake_timeout_sec と velocity_feedback_timeout_sec も適用します。いずれかのタイムアウト、停止要求、非常停止、Action cancel、フィードバック異常が発生した場合は原点復帰を中止し、ブレーキモード3と電流指令0 Aを指令します。異常後は手動RESETが成功するまでActionを受け付けません。

電流ランプと、origin_return_velocity_ramp_enabled=true の場合の速度ランプは steady_clock による実経過時間から各周期の指令値を計算するため、制御周期に多少の揺らぎがあっても設定した増加率を基準に変化します。速度ランプのON/OFFは電流ランプに影響しません。停止・CANCEL・STOP・非常停止・異常時の0指令とブレーキ指令にはランプを適用せず、従来どおり即時送信します。

origin_return_interval_mm と max_acceleration_distance_mm の例として、間隔1500 mm・窓幅500 mmなら、窓は0～500 mm、1500～2000 mm、3000～3500 mm、…となります。

## ビルド

```bash
cd /home/miquiteru/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to shoot_belt --symlink-install
source install/setup.bash
```

## 起動

まず `ros2_socketcan` を別ターミナルで起動します。

送信側:

```bash
ros2 launch ros2_socketcan socket_can_sender.launch.py interface:=can0 to_can_bus_topic:=/can_tx
```

受信側:

```bash
ros2 launch ros2_socketcan socket_can_receiver.launch.py interface:=can0 from_can_bus_topic:=/can_rx
```

3ノードを起動:

```bash
ros2 launch shoot_belt shoot_belt.launch.py
```

Actionを実行:

```bash
ros2 action send_goal /shoot_belt/execute sequence_interfaces/action/Sequence "{operation: 1}"
```

停止要求（GUIの「ブレーキ」ボタンも同じトピックを使用）:

```bash
ros2 topic pub --once /shoot_belt/stop std_msgs/msg/Empty "{}"
```

手動原点初期化:

```bash
ros2 service call /shoot_belt/reset_origin std_srvs/srv/Trigger "{}"
```

非常停止状態入力 (trueでブレーキ指令):

```bash
ros2 topic pub --once /shoot_belt/emergency_stop std_msgs/msg/Bool "{data: true}"
```
