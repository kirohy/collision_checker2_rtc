# 自己干渉の検査

JAXONでは [collision_checker](collision_checker/) の `CollisionCheckerComp` を制御プロセスとは別に50 Hzで動かす。起動時の `config_file` でモデルと検査するリンク対を指定する。

関節角 `collision_joint_states`、基準位置 `collision_base_pos`、基準姿勢 `collision_base_rpy` を受け取り、リンク対の最近傍点、方向、距離を `self_collision` に配信する。AutoStabilizerが全身IKの自己干渉回避に使う。

- [collision_checker_msgs](collision_checker_msgs/) にROSメッセージと制御用のC++型を置く。
- [collision_checker_tools](collision_checker_tools/) は座標変換と可視化に使う。
- [octomap_collision_check](octomap_collision_check/) はOctoMapを使う別のROSパッケージで、JAXONの自己干渉検査には不要。

## OctoMapを使う場合

開発・制御PCで通常の起動に必要なのは `collision_checker` とその依存先。操縦PCではこのリポジトリを使わない。全パッケージを一括で選ぶと任意機能も対象になるため、通常はワークスペース直下で `catkin build jaxon_bringup` など、使うパッケージを指定する。

地図との干渉を別途調べる場合だけ、[依存一覧](octomap_collision_check/package.xml)のOctoMap、MoveIt、jsk_recognition_msgsなどを用意し、`catkin build octomap_collision_check` を実行する。このノードは25 Hzで地図との距離を調べ、`~collisions` に配信する。JAXONの通常起動には含まれない。
