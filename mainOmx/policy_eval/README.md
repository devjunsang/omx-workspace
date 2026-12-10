# policy_eval

Offline checks for SmolVLA checkpoints. They need no simulator and no robot. Run them inside the
`robotis/lerobot-zenoh:1.4.2-amd64` image, with the cyclo workspace mounted at `/workspace`.

- `offline_eval.py CKPT OUT.json`: on the held-out real episodes 0, 5, …, 55, feeds the recorded
  images and state every 15 frames, predicts a 50-step chunk, and reports the mean |error| (rad)
  per arm and gripper, overall and by phase. It compares against two baselines: hold the current
  pose, and repeat the last action. Phase segments are read from the Isaac validation reports,
  mounted at `/sim_aug_validate60` (optional; "unknown" without them).
- `make_soup.py A B OUT [w]`: averages the weights of two checkpoints, which must come from the
  same base and the same dataset stats.
- `load_check.py MODEL_DIR`: loads a model exactly the way the cyclo lerobot engine does
  (validation, input pipeline, weights, processors). Mount the same `cyclo_brain` folders that
  `docker-compose.yml` mounts for `lerobot_server`.

The scores measure how close the predictions are to the recorded demos. They do not measure task
success. Real-robot success is UNVERIFIED.
