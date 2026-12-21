# 自己干渉の検査

JAXONでは [collision_checker](collision_checker/) の `CollisionCheckerComp` を制御プロセスとは別に50 Hzで動かす。起動時の `config_file` でモデルと検査するリンク対を指定する。

関節角 `collision_joint_states`、基準位置 `collision_base_pos`、基準姿勢 `collision_base_rpy` を受け取り、リンク対の最近傍点、方向、距離を `self_collision` に配信する。AutoStabilizerが全身IKの自己干渉回避に使う。

- [collision_checker_msgs](collision_checker_msgs/) にROSメッセージと制御用のC++型を置く。
- [collision_checker_tools](collision_checker_tools/) は座標変換と可視化に使う。
- [octomap_collision_check](octomap_collision_check/) はOctoMapを使う別のROSパッケージで、JAXONの自己干渉検査には不要。
