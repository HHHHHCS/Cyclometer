# Attitude EKF host tests

纯 C++17 主机测试，不依赖 ESP-IDF：

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror \
  -Icomponents/apps/include \
  components/apps/attitude/ekf/attitude_ekf.cpp \
  tests/attitude_ekf/attitude_ekf_test.cpp \
  -o /tmp/attitude_ekf_test && /tmp/attitude_ekf_test
```

传感器异常与内存安全可再加 `-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer` 运行。
