#!/bin/bash

# 计算几何模块编译脚本
# 作者：AI Assistant
# 用途：编译所有计算几何相关的C++程序

echo "=== 计算几何模块编译脚本 ==="
echo

# 检查编译器是否存在
if ! command -v g++ &> /dev/null; then
    echo "错误：未找到g++编译器，请确保已安装g++"
    exit 1
fi

# 设置编译选项
CXX="g++"
CXXFLAGS="-std=c++17 -O2 -Wall -Wextra"
CG_DIR="/home/engine/project/cg"

# 编译函数
compile_program() {
    local source_file="$1"
    local output_file="$2"
    local description="$3"
    
    echo "编译 $description..."
    echo "源文件: $source_file"
    echo "输出文件: $output_file"
    
    if $CXX $CXXFLAGS "$source_file" -o "$output_file"; then
        echo "✓ 编译成功: $output_file"
        echo "运行命令: ./$output_file"
        echo
    else
        echo "✗ 编译失败: $source_file"
        echo
    fi
}

# 编译基础几何工具
compile_program "$CG_DIR/Basic.cpp" "$CG_DIR/Basic" "基础几何工具"

# 编译Andrew凸包算法
compile_program "$CG_DIR/Andrew.cpp" "$CG_DIR/Andrew" "Andrew凸包算法"

# 编译多边形分析
compile_program "$CG_DIR/Polygon.cpp" "$CG_DIR/Polygon" "多边形分析"

# 编译碰撞检测
compile_program "$CG_DIR/Collision.cpp" "$CG_DIR/Collision" "碰撞检测"

# 编译几何计算演示
compile_program "$CG_DIR/GeometryDemo.cpp" "$CG_DIR/GeometryDemo" "几何计算演示"

echo "=== 编译完成 ==="
echo
echo "可执行文件列表："
for file in "$CG_DIR"/Basic "$CG_DIR"/Andrew "$CG_DIR"/Polygon "$CG_DIR"/Collision "$CG_DIR"/GeometryDemo; do
    if [ -f "$file" ]; then
        echo "  ✓ $file"
    fi
done
echo
echo "运行示例："
echo "  cd $CG_DIR"
echo "  ./Basic      # 运行基础几何工具测试"
echo "  ./Andrew     # 运行凸包算法测试"
echo "  ./Polygon    # 运行多边形分析测试"
echo "  ./Collision  # 运行碰撞检测测试"
echo "  ./GeometryDemo # 运行几何计算演示"