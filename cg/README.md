# 计算几何模块 (Computational Geometry)

这是一个完整的C++计算几何算法库，包含了常用的几何计算、凸包算法、多边形分析和碰撞检测功能。

## 📁 文件结构

```
cg/
├── Basic.cpp          # 基础几何工具类
├── Andrew.cpp         # Andrew凸包算法
├── Polygon.cpp        # 多边形分析工具
├── Collision.cpp      # 碰撞检测算法
├── GeometryDemo.cpp   # 几何计算演示
├── build.sh           # 编译脚本
└── README.md          # 本文档
```

## 🔧 编译和运行

### 快速编译
```bash
cd cg
./build.sh
```

### 手动编译
```bash
g++ -std=c++17 -O2 -Wall -Wextra Basic.cpp -o Basic
g++ -std=c++17 -O2 -Wall -Wextra Andrew.cpp -o Andrew
g++ -std=c++17 -O2 -Wall -Wextra Polygon.cpp -o Polygon
g++ -std=c++17 -O2 -Wall -Wextra Collision.cpp -o Collision
g++ -std=c++17 -O2 -Wall -Wextra GeometryDemo.cpp -o GeometryDemo
```

### 运行程序
```bash
./Basic        # 基础几何工具测试
./Andrew       # 凸包算法测试
./Polygon      # 多边形分析测试
./Collision    # 碰撞检测测试
./GeometryDemo # 几何计算演示
```

## 📚 模块详解

### 1. 基础几何工具 (Basic.cpp)

#### 核心功能
- **Point类**: 二维点的基础实现，支持向量运算
- **向量操作**: 点积、叉积、夹角计算
- **点线关系**: 点在直线/线段上的判断
- **距离计算**: 点到直线、点到线段的距离
- **投影反射**: 点在直线上的投影和反射
- **线段相交**: 线段与线段、线段与直线的相交检测
- **圆相关**: 圆与直线的交点、点在圆内判断

#### 主要算法
```cpp
// 向量夹角
double theta(const Vector& a, const Vector& b);

// 点到直线距离
double distance_to_line(const Point& a, const Point& b, const Point& p);

// 直线交点
Point get_line_intersection(const Point& A, const Point& B, const Point& C, const Point& D);

// 线段相交
bool has_segments_intersection(const Point& A, const Point& B, const Point& C, const Point& D);
```

### 2. Andrew凸包算法 (Andrew.cpp)

#### 核心功能
- **Andrew算法**: O(n log n)时间复杂度的凸包算法
- **凸包属性**: 周长、面积计算
- **点在凸包内**: 快速判断点是否在凸包内
- **旋转卡壳**: 求凸包直径（最远点对距离）
- **随机测试**: 生成随机点集进行算法验证

#### 主要算法
```cpp
// Andrew算法求凸包
std::vector<Point> andrew(std::vector<Point> points);

// 凸包周长
double convex_hull_perimeter(const std::vector<Point>& hull);

// 凸包面积
double convex_hull_area(const std::vector<Point>& hull);

// 旋转卡壳求直径
double rotating_calipers(const std::vector<Point>& hull);
```

### 3. 多边形分析 (Polygon.cpp)

#### 核心功能
- **基础属性**: 面积、周长、重心计算
- **凸性判断**: 判断多边形是否为凸多边形
- **简单多边形**: 检测多边形是否自相交
- **点在多边形内**: 射线法判断点与多边形关系
- **最小外接矩形**: 旋转卡壳算法求最小面积外接矩形
- **最远点对**: 计算多边形内最远点对距离

#### 主要算法
```cpp
// 多边形面积（鞋带公式）
double polygon_area(const std::vector<Point>& polygon);

// 点在多边形内（射线法）
bool is_point_inside_polygon(const Point& p, const std::vector<Point>& polygon);

// 凸多边形判断
bool is_convex_polygon(const std::vector<Point>& polygon);

// 最小外接矩形
std::vector<Point> find_min_rectangle(const std::vector<Point>& points);
```

### 4. 碰撞检测 (Collision.cpp)

#### 核心功能
- **OBB碰撞**: 定向包围盒的SAT碰撞检测
- **圆形碰撞**: 圆与圆、圆与OBB的碰撞检测
- **多边形碰撞**: 基于SAT的多边形碰撞检测
- **距离计算**: OBB之间的最短距离计算
- **包含检测**: 点在OBB内、点在多边形内判断

#### 主要算法
```cpp
// SAT碰撞检测
bool sat(const Box2d& vel, const Box2d& obs);

// 圆与圆碰撞
bool circle_circle_collision(const Circle& c1, const Circle& c2);

// 圆与OBB碰撞
bool circle_obb_collision(const Circle& circle, const Box2d& box);

// 多边形碰撞
bool polygon_polygon_collision(const Polygon& poly1, const Polygon& poly2);
```

### 5. 几何计算演示 (GeometryDemo.cpp)

#### 核心功能
- **三角形计算**: 外接圆、内切圆计算
- **圆交点**: 两圆交点的精确计算
- **德劳内三角化**: 简化版的三角剖分
- **沃罗诺伊图**: 沃罗诺伊图中心点展示
- **距离计算**: 各种几何距离计算

## 🎯 算法复杂度

| 算法 | 时间复杂度 | 空间复杂度 | 备注 |
|------|------------|------------|------|
| Andrew凸包 | O(n log n) | O(n) | 排序主导 |
| 旋转卡壳 | O(n) | O(1) | 需要先求凸包 |
| 点在多边形内 | O(n) | O(1) | 射线法 |
| SAT碰撞检测 | O(n²) | O(1) | n为多边形边数 |
| 最小外接矩形 | O(n) | O(n) | 旋转卡壳变种 |

## 🔬 数学原理

### 向量运算
- **点积**: `a·b = |a||b|cosθ`，用于投影、角度计算
- **叉积**: `a×b = |a||b|sinθ`，用于方向判断、面积计算

### 凸包算法
- **Andrew算法**: 利用单调链性质，分别构造上下凸包
- **旋转卡壳**: 利用凸包的对踵点性质，线性时间求直径

### 碰撞检测
- **SAT定理**: 两个凸形状不相交当且仅当存在分离轴
- **OBB表示**: 中心点+方向+半尺寸的参数化表示

## 🚀 应用场景

1. **计算机图形学**: 碰撞检测、可见性判断
2. **机器人学**: 路径规划、障碍物避让
3. **GIS系统**: 空间查询、区域分析
4. **游戏开发**: 物理引擎、碰撞响应
5. **CAD/CAM**: 几何建模、加工路径规划

## 📖 学习建议

1. **从基础开始**: 先掌握Basic.cpp中的基础几何概念
2. **理解算法原理**: 重点理解Andrew算法和SAT定理
3. **实践验证**: 运行测试程序，观察算法行为
4. **扩展应用**: 基于现有代码开发新的几何应用

## 🐛 常见问题

### Q: 编译时出现math函数未定义错误
A: 确保链接了数学库，在Makefile中添加`-lm`选项

### Q: 浮点数精度问题
A: 代码中使用EPS=1e-10作为精度阈值，可根据需要调整

### Q: 凸包算法结果不正确
A: 检查输入点是否包含重复点，算法已包含去重逻辑

## 📄 许可证

本项目采用MIT许可证，可自由使用和修改。

## 🤝 贡献

欢迎提交Issue和Pull Request来改进这个计算几何库！

---

*最后更新: 2024年*