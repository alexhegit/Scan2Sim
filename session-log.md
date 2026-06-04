# Scan2Sim Session Log

## Session 2026-06-02 ~ 2026-06-04

- **Repo**: `https://github.com/alexhegit/Scan2Sim.git`
- **Local Path**: `/media/alex/MD4T/Repo/Scan2Sim`
- **Branch**: `main`

### Completed

| # | Task | Status |
|---|------|--------|
| 1 | 项目初始化：目录结构、pyproject.toml、.gitignore | ✅ |
| 2 | 核心模块：mesh_loader、mesh_processor、physics_props、mjcf_builder、pipeline | ✅ |
| 3 | Apple 资产转换（首个示例） | ✅ |
| 4 | 批量转换：galic、ginger、lemon、teacup | ✅ |
| 5 | 目录重构：assets/（源数据）+ mjcf/（生成资产）分离 | ✅ |
| 6 | Git LFS 管理大文件 | ✅ |
| 7 | CLI 子命令：batch、convert、list、validate、info、viewer | ✅ |
| 8 | CLI 高级功能：--config、--dry-run、--density/--color 覆盖 | ✅ |
| 9 | 文档更新：README.md、AGENTS.md | ✅ |
| 10 | Ginger 可视化预览图 | ✅ |

### Key Decisions

- 不简化 Mesh（保留 UV/纹理），使用原始高面数
- 碰撞几何用凸包（单 hull），未用 V-HACD
- 纹理饱和度低，用 material rgba 调色增强
- mjcf/ 目录 gitignored，可重新生成

### Next Ideas (Optional)

- [ ] Mesh 简化（保留 UV，需 Open3D）
- [ ] V-HACD 凸分解（凹形物体精确碰撞）
- [ ] 更多物体类型支持
- [ ] 测试覆盖提升
- [ ] CI/CD 配置
