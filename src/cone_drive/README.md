## S자 트랙 튜닝 체크포인트
- 코너 진입/탈출 반응이 빠르거나 흔들릴 때: `kp`, `max_yaw_rate`, `smoothing_alpha` 조정
- 커브 구간 속도가 부담스러울 때: `speed`, `min_curve_speed_ratio` 조정
- 한쪽 콘만 인식될 때 경로가 치우칠 때: `single_cone_offset`, `max_pair_dist_diff` 조정
- 전방 장애물/콘 근접 정지 타이밍 조정: `emergency_stop_dist` 조정
