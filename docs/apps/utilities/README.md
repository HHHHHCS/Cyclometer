# utilities 组件

`utilities` 是 `apps` 内的头文件工具集合，当前唯一实现是模板类 `Publisher<T>`（位于 `utilities/include/data_publisher`）。它提供线程安全的订阅/退订/发布骨架，供 GNSS、IMU、导航状态和骑行里程等服务复用。

- 源码：[components/apps/utilities](../../../components/apps/utilities/)
- 唯一模板实现：[data_publisher.hpp](../../../components/apps/utilities/include/data_publisher/data_publisher.hpp)
- 头文件导航：[utilities/include/README.md](include/README.md)

## 架构

`Publisher<T>` 是纯头文件模板，无独立 .cpp，也不在 `components/apps/CMakeLists.txt` 的 `src_dirs` 中注册；它通过 `priv_include_dirs utilities/include` 被 `apps` 内部使用。

```text
subscribe(callback) ──> subscribers_ map<id, callback>（mutex）
publish(data) ──> 在锁内复制全部 callback ──> 解锁 ──> 顺序调用副本
unsubscribe(id) ──> 锁内 erase，返回是否移除
```

- `subscribe()` 拒绝空 `std::function`，返回 `kInvalidSubscriptionId (0)`；否则分配从 1 开始递增的 `uint64_t` id。
- `publish()` 在锁内复制回调列表，解锁后依次调用，因此回调内可再次订阅/退订或触发其他发布；发布期间的退订不会阻止已复制到本次列表的回调执行。
- `unsubscribe()` 对 id 0 或未知 id 返回 `false`，成功删除返回 `true`。没有独立线程、最新值缓存或合并节流；回调执行线程就是调用 `publish()` 的线程。

## 子组件文档

| 子组件 | 文档 | 说明 |
| --- | --- | --- |
| data_publisher | [include/data_publisher/README.md](include/data_publisher/README.md) | `Publisher<T>` 模板契约与使用边界 |
| include | [include/README.md](include/README.md) | 头文件目录导航 |

## 基线规则

- `Publisher<T>` 只负责订阅表与发布顺序；不缓存最新值，不做去重/合并，不保证 `unordered_map` 的订阅回调顺序，也不为回调提供异常隔离。
- 必须保留“锁内复制、锁外调用”的语义，避免回调阻塞或重入时持锁；回调应短小，并自行保证其捕获对象的生命周期。
- `unsubscribe()` 成功只表示从后续发布列表中移除，不等待已经在途的回调；对象析构也不等待回调返回。订阅方负责用 weak_ptr/所有权设计防止悬空。
- id 0 保留为无效；空回调不得注册；不得把订阅 id 当持久化标识。当前 id 仅进程内单调递增。
- `Publisher` 是 `apps` 内部工具，不放入公共 `include` 头文件；新生产者应复用它，不要新增自建回调表。

## 使用说明

在需要发布数据的组件内持有 `Publisher<T>`，在公共方法中转发 `subscribe()`/`unsubscribe()`；在数据准备好后调用 `publish(const T&)`。回调在发布者线程同步执行。

```cpp
Publisher<MyData> publisher;
auto id = publisher.subscribe([](const MyData &data) {
    // 短小、无阻塞的消费逻辑；捕获对象生命周期由订阅方保证
});
if (id != Publisher<MyData>::kInvalidSubscriptionId) {
    publisher.publish(data);
    publisher.unsubscribe(id);
}
```

- 多线程并发调用 `subscribe()`/`unsubscribe()`/`publish()` 是安全的（订阅表互斥量保护），但 `publish()` 的回调仍同步运行在各自调用线程。
- 发布方退出前应先停止产生线程，再由上层取消订阅并释放订阅对象；不能只靠 `unsubscribe()` 保证在途回调结束。

## 开发方法

### 既定架构

`utilities` 是 `apps` 内部横切工具；事件所有权归各服务，`Publisher<T>` 只提供回调分发，不参与业务状态。新的采集/融合/骑行服务应复用该模板，并沿用“服务持有 publisher、订阅方持有生命周期安全的回调”的模式。

### 设计路线

1. 先确认需求是否只是多订阅者广播；需要最新值缓存、合并、优先级或异步队列时，应在具体服务中设计，不把策略塞进 `Publisher`。
2. 若确需扩展模板，先说明对复制/锁外调用/退订语义的影响，再修改头文件并检查所有使用点（`GNSSMonitor`、`ImuMonitor`、`NavigationStateService`、`OdoTripService`）。
3. 回调生命周期在调用方用 `weak_ptr` 或明确所有权解决；并发路径需说明析构顺序。最后做 `idf.py build` 并更新本 README 与 data_publisher 文档。

## 禁止行为

- 禁止在 `publish()` 持锁时调用回调；禁止假设回调顺序、缓存最新值或依赖 `unsubscribe()` 等待在途回调。
- 禁止注册空回调、把 id 0 当有效 id，或在析构 `Publisher` 后继续发布/退订。
- 禁止让回调长时间阻塞、持业务锁、直接调用 LVGL 或做大量文件 I/O；禁止用裸指针捕获无生命周期的对象。
- 禁止为某个消费者在 `Publisher` 内加入业务过滤/状态语义，禁止把它改成跨任务异步队列而不重新设计错误与生命周期边界。
