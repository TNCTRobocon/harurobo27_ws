# shoot_belt_measurement

shoot_belt のサービス要求、Action送受信、サーバー内部の処理段階、目標電流指令、CAN受信までの遅延を計測し、位置・角速度の時系列とともにCSVへ保存する ROS 2 パッケージです。can_socketcan_common::CanReceiver を使用します。

## 計測内容

- /shoot_belt/execute に operation=1 の Action Goal を1回送信する。
- サービス要求受信時刻と、Action Client API の Goal 送信直前時刻を個別に記録する。Action送信直前をAction基準時刻0とする。
- shoot_belt Action ServerからGoal UUID付きの時刻イベントを受信し、サーバー受信・受理判断・受理後コールバック・実行スレッド開始を記録する。
- サーバー内部の初期フィードバック確認、電流制御モード指令、モードフィードバック確認、最初の非ゼロ電流指令の各時刻を記録する。
- shoot_belt が各Goal受理時にUUIDと紐付けて通知する、アクション開始時点で確定した最終指示電流を記録する。GUIによる後続の設定変更の影響は受けない。
- Action Client側のGoal受理応答と、Action結果コールバック受信時刻を記録する。
- can_interface（既定値 can0）を直接受信し、標準CAN ID 0x100、DLC=4のfloat32 little-endianフレームから、絶対値が current_zero_epsilon_a を超える最初の電流指令を検出する。初期化時の0 Aフレームは除外する。
- CAN ID 0x231（実モーター電流フィードバック [A]）、0x210（速度）、0x220（位置）、0x232（温度）をDLC=4のfloat32 little-endianとして受信する。0x231は指令値0x100とは別の実電流値として扱う。
- 最初の非ゼロ電流CANフレーム受信時点の最新位置を基準にし、位置変化しきい値を連続サンプルで超えた場合に位置変化を確定する（既存計測）。
- shoot_belt が最初の非ゼロ電流指令をPublishしたsteady_clock時刻を別の基準にし、その時刻以前で最も新しい位置フィードバックを開始位置として、同じしきい値・連続サンプル数で位置変化を検出する。タイミングイベントの受信が遅れた場合は保持済み位置履歴をPublish時刻以降について再評価する。
- Publish基準の位置変化について、最初にしきい値を超えた位置サンプル時刻と、連続サンプル数を満たして確定した時刻の両方を記録する。基準時点の位置が取得できない、または古い場合は時間を推定せず空欄とする。
- Action開始からAction終了まで、位置・速度・実電流フィードバック（CAN ID 0x231）の更新ごとに最新値と各サンプルの時刻・経過時間・サンプル年齢を保存する。Action外の電流サンプルは、そのActionのtimeseriesには含めない。
- CAN ID 0x232の現在温度を常時受信し、Action Goal送信直前の最新値をそのActionの温度として固定する。フィードバックの経過時間が temperature_feedback_max_age_sec を超える場合、または未受信の場合は温度を未取得とする。
- 各イベントは同一ホストの std::chrono::steady_clock で計測する。サーバーイベントはGoal UUIDで対象Actionに対応付ける。
- measurement_position_mm で指定した、各Action開始位置からの移動距離に到達した時刻を位置サンプル間で補間する。
- その時刻を挟むCAN ID 0x210の角速度サンプルを時間補間し、指定移動距離での角速度 [rad/s] を抽出する。前後の角速度サンプル間隔が50 msを超える場合は、推定値を作らず計測失敗とする。
- Action完了後、Goalが受理され、非ゼロの指示電流CANを確認できた射出について、ターミナルから飛距離 [m] の入力を受け付ける。入力はROS 2コールバックとは別スレッドで処理する。
- 飛距離入力後、~/.ros/shoot_belt_measurement/summary.csv に実験一覧を1行追記する。角速度を取得できなかった場合も飛距離と他の値は保存し、角速度欄は空欄にする。

CANフレームは CanReceiver::receive() がSocketCANソケットから返した直後に検出します。Action送信時刻、電流CAN受信時刻、位置・速度フレーム受信時刻はすべて std::chrono::steady_clock で記録します。送信側ソケットからのローカルループバック受信を利用するため、SocketCANのループバックが有効である必要があります。ハードウェアタイムスタンプではないため、CSVの時刻は物理バス上の厳密な送信時刻ではなく、Linux SocketCAN受信経路でユーザー空間に届いた時刻です。

位置変化の基準位置は、同じ受信スレッドで電流CANフレームより前に処理した最新の位置フィードバックです。ROSトピックのコールバック順序やROS時刻との変換には依存しません。

## ビルド

```bash
source /opt/ros/jazzy/setup.bash
cd ~/harurobo27_ws
colcon build --packages-up-to shoot_belt shoot_belt_measurement --symlink-install
source install/setup.bash
```

## 起動・計測

shoot_belt と shoot_belt_measurement は、今回の計測機能を含むバージョンに両方ともビルドしてください。shoot_belt は /shoot_belt/timing_event にGoal UUID付きのサーバーイベントを、/shoot_belt/action_current_setpoint にGoal UUIDと受理時点の最終指示電流をpublishします。shoot_belt_measurement は両トピックを購読し、同時に同じ can0 を独立したSocketCANソケットで受信します。

    source /opt/ros/jazzy/setup.bash
    cd ~/harurobo27_ws
    source install/setup.bash
    ros2 launch shoot_belt_measurement measurement.launch.py

計測開始は、次のいずれかで要求できます。

1. ジョイスティックの /joy メッセージで、2番目のボタン（0始まりの buttons[1]）を押す。
2. 従来どおり、ROS 2サービスを直接呼び出す。

    source /opt/ros/jazzy/setup.bash
    cd ~/harurobo27_ws
    source install/setup.bash
    ros2 service call /shoot_belt_measurement/start std_srvs/srv/Trigger "{}"

measurement.launch.py は計測ノードに加えて shoot_belt_measurement_joy を起動します。このノードは /joy の buttons[1] の押下立ち上がり（0→非0）を検出し、/shoot_belt_measurement/start に std_srvs/srv/Trigger のリクエストを1回送信します。ボタンを押し続けても連続送信せず、一度離して再度押すと次のリクエストを送信します。Joyノード起動時の最初のメッセージはボタン状態の初期化に使用するため、起動時にbutton[1]が押されていても開始しません。ボタンを一度離してから押してください。

サービスが起動直後で未検出の場合、ボタン押下後最大 service_wait_timeout_sec（初期値2.0秒）だけ利用可能になるのを待ちます。時間内にサービスが利用可能にならなければ、ターミナルにエラーを表示します。サービスが計測中などの理由で要求を拒否した場合も、応答メッセージを表示します。

サービス要求を受け付けると、Action Server と新しい位置CANフィードバックが利用可能になった時点で operation=1 の Goal を1回送信します。つまり、ボタン押下またはサービス呼び出しが射出開始のトリガーです。別途 /shoot_belt/execute の Action Goal を送る必要はありません。ノード起動だけではモーター動作を開始しません。同時に複数の計測を開始することはできません。ジョイスティックドライバー（例: ros2 run joy joy_node）は別途起動してください。

Action完了後、shoot_belt_measurement を起動したターミナルに飛距離 [m] の入力欄が表示されます。値を入力すると実験一覧CSVに追記します。飛距離入力が完了するまでは、次の計測開始サービスは受け付けません。`ros2 launch` 経由ではノードの標準入力がパイプになるため、入力は起動元の制御端末（`/dev/tty`）から読み取ります。制御端末のないバックグラウンド実行では対話入力できません。

## CSV出力

実験一覧は ~/.ros/shoot_belt_measurement/summary.csv に追記します。従来の詳細計測CSVは ~/.ros/shoot_belt_measurement/<日時>/ に実験ごとに保存します。

- ~/.ros/shoot_belt_measurement/summary.csv: 実験一覧。列は timestamp,initial_current_a,command_current_a,measurement_position_mm,angular_velocity_rad_s,distance_m,temperature_c。temperature_c はAction Goal送信直前に取得したCAN ID 0x232の温度 [℃]。initial_current_a はCAN ID 0x100で受信した最初の非ゼロ指令値、command_current_a はshoot_beltがGoal受理時に確定した最終指示電流です。既存CSVの旧 command_current_a 列は実際には初期電流だったため、次回保存時に initial_current_a へ移し、新しい command_current_a は過去分を空欄として履歴を維持します。
- ~/.ros/shoot_belt_measurement/<日時>/summary.csv: 従来の電流CAN受信・位置変化・最大速度などに加え、initial_current_a、command_current_a、Publish基準の位置変化初検出・確定までの時間、サービス受信→Action送信、Action送信→サーバーGoal受信、受理判断、実行開始、初期フィードバック確認、モード切替、最初の非ゼロ電流指令、Action結果受信までの区間時間を保存します。計測できなかった値・区間は空欄です。
- ~/.ros/shoot_belt_measurement/<日時>/events.csv: イベント名、Goal UUID、steady_clockのナノ秒時刻、サービス受信からの経過時間、Action送信からの経過時間を時系列で保存します。
- ~/.ros/shoot_belt_measurement/<日時>/timeseries.csv: Action開始からの位置・速度・実電流フィードバックのサンプル時刻と値。各行の updated_signal はその行を追加した信号（position、velocity、current）を示す。各信号の値は最新サンプルを保持し、*_age_ms でサンプルの古さを確認できます。電流列は current_feedback_sample_elapsed_ms、current_feedback_a、current_feedback_age_ms です。

## Joyによる計測開始

measurement.launch.py は shoot_belt_measurement_joy も起動します。/joy (sensor_msgs/msg/Joy) の2番目のボタン、すなわち0始まりの buttons[1] が押された瞬間に /shoot_belt_measurement/start (std_srvs/srv/Trigger) を1回呼び出します。押し続けている間は再送せず、ボタンを離してから再度押すと次の要求を送ります。Joy受信開始時の最初のメッセージは状態初期化に使うため、起動時にボタンが押されていても計測を開始しません。

Joy設定は config/measurement.yaml の shoot_belt_measurement_joy セクションにあります。joy_topic は既定で /joy、joy_button_index は既定で1、service_wait_timeout_sec はサービス発見待ち時間で既定2.0秒です。サービスが使用中などで要求を拒否した場合、または時間内にサービスが利用可能にならなかった場合はターミナルに結果を表示します。ジョイスティックドライバー（例: ros2 run joy joy_node）は別途起動してください。手動の ros2 service call /shoot_belt_measurement/start std_srvs/srv/Trigger \"{}\" も引き続き使用できます。

## 主なパラメータ

config/measurement.yaml を参照してください。measurement_position_mm は各Actionの開始位置からの移動距離 [mm] です（初期値300.0 mm）。can_interface は受信するLinux CANインターフェース、can_error_log_path と can_error_log_interval_sec は共通ライブラリの受信エラーログ設定です。temperature_feedback_max_age_sec はAction送信時に採用する温度フィードバックの最大経過時間 [s]（初期値1.0秒）です。特に position_change_threshold_mm と position_change_confirmation_samples は位置フィードバックのノイズに合わせて調整します。

current_can_to_position_change_ms は最初のしきい値交差までの時間です。current_can_to_position_confirmation_ms は連続サンプル条件を満たすまでの時間です。


## タイミング計測の注意

タイミングイベントは同じLinuxホスト上で動作する shoot_belt と shoot_belt_measurement の steady_clock を比較します。ノードを別PCへ分けるとsteady_clockの基準時刻が異なるため、このままではノード間の遅延を正しく計算できません。また、server_first_nonzero_current_published はROS Publisher APIの呼び出し時刻であり、物理CANバス上の送信時刻ではありません。CAN側の時刻は従来どおり SocketCAN ソケットで受信した時刻です。
