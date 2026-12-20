# utilities/data_publisher 子组件

`Publisher<T>` 是 `apps` 内部的线程安全广播模板：维护回调订阅表，在 `publish(const T&)` 时复制并调用所有订阅者。它是头文件模板，不是独立线程或数据缓存。

- 实现：[data_publisher.hpp](../../../../../components/apps/utilities/include/data_publisher/data_publisher.hpp)
- 上级文档：[utilities/README.md](../../README.md)

## 架构

```text
Publisher<T>
  ├─ mutex subscribers_mutex_
  ├─ unordered_map<SubscriptionId, Subscriber> subscribers_
  ├─ next_subscription_id_（从 1 开始）
  ├─ subscribe()  -> id 或 0（空回调）
  ├─ unsubscribe()-> bool
  └─ publish()    -> 锁内复制回调 -> 锁外依次调用
```

- `Subscriber = std::function<void(const T&)>`，`SubscriptionId = uint64_t`，`kInvalidSubscriptionId = 0`。
- 模板没有 .cpp、线程或定时器；其 `publish()` 在调用线程同步执行所有回调。模板本身不负责回调捕获对象的生命周期、异常或业务过滤。
- 对象不可通过本模板进行拷贝控制；它通常作为服务 `Impl` 的成员，由服务生命周期管理。

## 子组件文档

无独立子目录子组件；上级组件见 [utilities/README.md](../../README.md)。

## 基线规则

- 必须保留 `publish()` 的“锁内复制、锁外调用”：回调可以在回调内再次发布或退订，但不能依赖发布表在调用期间保持锁。
- `subscribe()` 遇到空回调返回 `0`；有效 id 从 `1` 开始单调递增；`unsubscribe()` 对未知/零 id 返回 `false`，成功返回 `true`。
- 不保证回调调用顺序（`unordered_map`），不合并相同值，不缓存最新值，不等待在途回调，也不为回调异常做捕获。
- 调用方必须保证 `T` 数据在同步 `publish()` 调用期间有效，并保证订阅回调捕获对象的生命周期；跨线程析构必须先停止发布线程并处理在途回调。

## 使用说明

```cpp
Publisher<Foo> bus;
auto id = bus.subscribe([](const Foo &value) {
    // 只做短小同步处理
});
if (id != 0) {
    bus.publish(foo);
    (void)bus.unsubscribe(id);
}
```

- `subscribe()`/`unsubscribe()`/`publish()` 可从多个线程调用；`publish()` 的回调在调用线程中执行，所以阻塞成本由发布者承担。
- 需要“最新快照”时由服务另存 `latest_*` 并在锁内拷贝（如 `ImuMonitor`/`NavigationStateService`），不要假设 `Publisher` 提供缓存。
- 需要避免旧订阅污染新会话时，回调应捕获 `weak_ptr`（参考 `UiProxy` 的 `UiStore` 订阅）。

## 开发方法

### 既定架构

`Publisher<T>` 是 `apps` 的通用广播基础设施，服务负责数据所有权与订阅方法转发；它不参与业务规则。新服务直接使用该模板，不复制订阅表实现。

### 设计路线

1. 先在服务公共头文件定义数据结构和 `subscribe()`/`unsubscribe()` 契约，再在 `Impl` 中持有 `Publisher<T>`。
2. 发布前在服务内完成数据构造与必要快照；`publish()` 只做广播。若需要最新值缓存、去重或异步化，应在服务层设计并写清并发/生命周期。
3. 对模板的改动必须检查所有实例化点（GNSS/IMU/导航/骑行）并验证 `idf.py build`；同步更新上级 utilities 文档。

## 禁止行为

- 禁止把 `publish()` 改成持锁执行回调、在回调中依赖锁可重入，或让 `unsubscribe()` 等待在途回调（除非同时重做生命周期契约）。
- 禁止让 `Publisher` 缓存/合并数据、保证回调顺序或吞掉回调异常；禁止把空回调注册为有效订阅。
- 禁止在回调中长时间阻塞、直接驱动显示/LVGL、做大量文件 I/O 或访问已销毁的捕获对象；禁止依赖析构 `Publisher` 来等待回调。
