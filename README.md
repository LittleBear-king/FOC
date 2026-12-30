# FOC NextGen – pure C11 research & industrial motor-control platform

独立重写分支；不依赖旧仓库固件。当前不是实机可上电发布版本。
详见 [architecture](docs/architecture.md)、[验证计划](docs/validation.md)。

```sh
cmake -S . -B build-host -DCMAKE_BUILD_TYPE=Release
cmake --build build-host -j
ctest --test-dir build-host --output-on-failure
```
