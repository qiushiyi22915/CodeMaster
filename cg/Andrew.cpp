#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>
#include <iomanip>

const double EPS = 1e-10;

// 点
class Point {
public:
  double x, y;
  Point(double x = 0, double y = 0) : x(x), y(y) {}

  Point operator+(const Point& p) const { return Point(x + p.x, y + p.y); }
  Point operator-(const Point& p) const { return Point(x - p.x, y - p.y); }
  Point operator*(double a) const { return Point(x * a, y * a); }
  Point operator/(double a) const { return Point(x / a, y / a); }

  double lengthSquared() const { return x * x + y * y; }
  double normSquared() const { return x * x + y * y; }
  double length() const { return sqrt(lengthSquared()); }
  double norm() const { return sqrt(normSquared()); }

  bool operator<(const Point& p) const { return x != p.x ? x < p.x : y < p.y; }
  bool operator==(const Point& p) const { 
    return fabs(x - p.x) < EPS && fabs(y - p.y) < EPS; 
  }

  void print() const { 
    std::cout << std::fixed << std::setprecision(3) << "(" << x << ", " << y << ")"; 
  }
};

typedef Point Vector;

bool cmp(const Point& a, const Point& b) { return a.x != b.x ? a.x < b.x : a.y < b.y; }

double cross(const Point& p, const Point& a, const Point& b) {
  Vector u = b - a;
  Vector v = p - a;
  return u.x * v.y - u.y * v.x;
}

// Andrew算法求凸包
std::vector<Point> andrew(std::vector<Point> points) {
  int k = 0, n = points.size();
  if (n < 3) return points;

  // 去重
  std::sort(points.begin(), points.end());
  points.erase(std::unique(points.begin(), points.end()), points.end());
  n = points.size();
  if (n < 3) return points;

  std::vector<Point> hull(2 * n);

  // 求下凸包
  for (int i = 0; i < n; i++) {
    while (k > 1 && cross(hull[k - 2], hull[k - 1], points[i]) <= 0) k--;
    hull[k++] = points[i];
  }

  // 求上凸包
  int t = k;
  for (int i = n - 2; i >= 0; i--) {
    while (k > t && cross(hull[k - 2], hull[k - 1], points[i]) <= 0) k--;
    hull[k++] = points[i];
  }

  hull.resize(k - 1);
  return hull;
}

// 计算凸包周长
double convex_hull_perimeter(const std::vector<Point>& hull) {
  if (hull.size() < 2) return 0;
  
  double perimeter = 0;
  int n = hull.size();
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    perimeter += (hull[j] - hull[i]).length();
  }
  return perimeter;
}

// 计算凸包面积（使用鞋带公式）
double convex_hull_area(const std::vector<Point>& hull) {
  if (hull.size() < 3) return 0;
  
  double area = 0;
  int n = hull.size();
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    area += hull[i].x * hull[j].y - hull[j].x * hull[i].y;
  }
  return fabs(area) / 2.0;
}

// 判断点是否在凸包内（包括边界）
bool point_in_convex_hull(const Point& p, const std::vector<Point>& hull) {
  if (hull.size() < 3) return false;
  
  int n = hull.size();
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    if (cross(p, hull[i], hull[j]) > EPS) {
      return false;
    }
  }
  return true;
}

// 旋转卡壳算法求凸包直径（最远点对距离）
double rotating_calipers(const std::vector<Point>& hull) {
  if (hull.size() < 2) return 0;
  if (hull.size() == 2) return (hull[1] - hull[0]).length();
  
  int n = hull.size();
  double max_distance = 0;
  
  // 找到y坐标最小的点作为起点
  int start = 0;
  for (int i = 1; i < n; i++) {
    if (hull[i].y < hull[start].y || 
        (fabs(hull[i].y - hull[start].y) < EPS && hull[i].x < hull[start].x)) {
      start = i;
    }
  }
  
  int j = 1;
  for (int i = 0; i < n; i++) {
    int next_i = (i + 1) % n;
    
    // 旋转对踵点
    while (true) {
      int next_j = (j + 1) % n;
      double current_cross = fabs(cross(hull[next_i], hull[i], hull[j]));
      double next_cross = fabs(cross(hull[next_i], hull[i], hull[next_j]));
      
      if (next_cross > current_cross + EPS) {
        j = next_j;
      } else {
        break;
      }
    }
    
    // 更新最大距离
    max_distance = std::max(max_distance, (hull[i] - hull[j]).length());
    max_distance = std::max(max_distance, (hull[next_i] - hull[j]).length());
  }
  
  return max_distance;
}

// 生成随机点集用于测试
std::vector<Point> generate_random_points(int n, double min_coord = -10, double max_coord = 10) {
  std::vector<Point> points;
  points.reserve(n);
  
  for (int i = 0; i < n; i++) {
    double x = min_coord + (max_coord - min_coord) * (rand() / (double)RAND_MAX);
    double y = min_coord + (max_coord - min_coord) * (rand() / (double)RAND_MAX);
    points.emplace_back(x, y);
  }
  
  return points;
}

// 测试函数
void test_andrew_algorithm() {
  std::cout << "=== Andrew凸包算法测试 ===" << std::endl;
  
  // 测试用例1：简单多边形
  std::cout << "\n1. 简单多边形测试：" << std::endl;
  std::vector<Point> points1 = {{1, 2}, {5, 8}, {-1, 3}, {10, 3}, {-1, -2}, {-2, -1}, {0, 0}, {5, 2}, {3, 4}, {3, 1}};
  
  std::cout << "原始点集：" << std::endl;
  for (const Point& p : points1) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  std::vector<Point> hull1 = andrew(points1);
  
  std::cout << "凸包顶点：" << std::endl;
  for (const Point& p : hull1) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  std::cout << "凸包周长: " << convex_hull_perimeter(hull1) << std::endl;
  std::cout << "凸包面积: " << convex_hull_area(hull1) << std::endl;
  std::cout << "凸包直径: " << rotating_calipers(hull1) << std::endl;
  
  // 测试用例2：矩形
  std::cout << "\n2. 矩形测试：" << std::endl;
  std::vector<Point> points2 = {{0, 0}, {4, 0}, {4, 3}, {0, 3}, {2, 1}, {1, 2}};
  
  std::vector<Point> hull2 = andrew(points2);
  std::cout << "凸包顶点：" << std::endl;
  for (const Point& p : hull2) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  std::cout << "凸包周长: " << convex_hull_perimeter(hull2) << std::endl;
  std::cout << "凸包面积: " << convex_hull_area(hull2) << std::endl;
  std::cout << "凸包直径: " << rotating_calipers(hull2) << std::endl;
  
  // 测试用例3：圆形点集
  std::cout << "\n3. 圆形点集测试：" << std::endl;
  std::vector<Point> points3;
  for (int i = 0; i < 20; i++) {
    double angle = 2 * M_PI * i / 20;
    double radius = 5 + (rand() / (double)RAND_MAX - 0.5); // 添加一些随机性
    points3.emplace_back(radius * cos(angle), radius * sin(angle));
  }
  
  std::vector<Point> hull3 = andrew(points3);
  std::cout << "原始点数: " << points3.size() << ", 凸包顶点数: " << hull3.size() << std::endl;
  std::cout << "凸包周长: " << convex_hull_perimeter(hull3) << std::endl;
  std::cout << "凸包面积: " << convex_hull_area(hull3) << std::endl;
  std::cout << "凸包直径: " << rotating_calipers(hull3) << std::endl;
  
  // 测试用例4：点在凸包内判断
  std::cout << "\n4. 点在凸包内判断测试：" << std::endl;
  Point test_point1(2, 1);  // 应该在凸包内
  Point test_point2(10, 10); // 应该在凸包外
  Point test_point3(0, 0);  // 应该在凸包内
  
  std::cout << "点 "; test_point1.print(); 
  std::cout << " 在凸包内: " << std::boolalpha << point_in_convex_hull(test_point1, hull1) << std::endl;
  std::cout << "点 "; test_point2.print(); 
  std::cout << " 在凸包内: " << std::boolalpha << point_in_convex_hull(test_point2, hull1) << std::endl;
  std::cout << "点 "; test_point3.print(); 
  std::cout << " 在凸包内: " << std::boolalpha << point_in_convex_hull(test_point3, hull1) << std::endl;
  
  // 测试用例5：随机点集
  std::cout << "\n5. 随机点集测试：" << std::endl;
  srand(42); // 固定随机种子以便重现结果
  std::vector<Point> random_points = generate_random_points(50, -10, 10);
  std::vector<Point> hull_random = andrew(random_points);
  
  std::cout << "随机点数: " << random_points.size() << ", 凸包顶点数: " << hull_random.size() << std::endl;
  std::cout << "凸包周长: " << convex_hull_perimeter(hull_random) << std::endl;
  std::cout << "凸包面积: " << convex_hull_area(hull_random) << std::endl;
  std::cout << "凸包直径: " << rotating_calipers(hull_random) << std::endl;
}

int main() {
  test_andrew_algorithm();
  return 0;
}