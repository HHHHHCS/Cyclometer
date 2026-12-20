# 项目文档

本目录是 `h_cyclometer` 的文档入口，用来说明各组件和子组件的职责边界、架构、基线规则、使用方式、开发路线与禁止行为。当前 apps 文档采用 `docs/components/<一级组件>/` 布局：目录名取自 `components/apps/` 下的一级目录，组件与子组件都使用具名文档（例如 `hmi/hmi.md`、`hmi/hmi-screen.md`），由主文档导航到子组件文档及源码。`include` 或源码嵌套目录不单独建立文档目录。

当前先完成 `apps` 的整理；`bsp` 和 `platform_abstraction` 尚未按同一结构归档。`docs` 是开发前的阅读入口，不替代源码、构建结果和 `WORKLOG.md`；发现不一致时应以当前源码和 `WORKLOG.md` 为准，并同步修正文档。

## 文档导航

- [apps 组件文档导航](components/README.md) — 对应 [components/apps](../components/apps/)
- [SD on IO36/37 Decision](sd-on-io36-37-decision.md) — 尚未归入组件目录的既有硬件决策记录

## 文档约定

- 组件文档固定说明：架构、子组件文档、基线规则、使用说明、开发方法（既定架构与设计路线）和禁止行为。
- 每个 `docs/components/<组件>/` 目录以同名主文档 `<组件>.md` 作为导航；子组件文档使用 `<组件>-<子组件>.md`，详细设计使用 `*-architecture.md`，契约使用可识别的名称（如 `MAP-1-yuhang-package-contract.md`）。
- 不要给每份组件或子组件文档都命名为 `README.md`；`README.md` 只作为目录入口。
- 源码目录或子组件变化时，更新 `docs/components/<组件>/` 下的具名文档与 `docs/components/README.md` 导航；头文件通过组件文档直接链接源码，不生成 `include` 文档目录。
- 文档中的“当前”指本次整理时仓库中的实现；修改行为、状态码、阈值或依赖后，必须同步更新对应组件文档。
