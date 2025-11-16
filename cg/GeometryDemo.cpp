#include <iostream>
#include <vector>
#include <iomanip>
#include <cmath>

const double EPS = 1e-10;

// 基础点类
class Point {
public:
  double x, y;
  Point(double x = 0, double y = 0) : x(x), y(y) {}

  Point operator+(const Point& p) const { return Point(x + p.x, y + p.y); }
  Point operator-(const Point& p) const { return Point(x - p.x, y - p.y); }
  Point operator*(double a) const { return Point(x * a, y * a); }
  Point operator/(double a) const { return Point(x / a, y / a); }

  double lengthSquared() const { return x * x + y * y; }
  double length() const { return sqrt(lengthSquared()); }

  bool operator<(const Point& p) const { return x != p.x ? x < p.x : y < p.y; }
  bool operator==(const Point& p) const { 
    return fabs(x - p.x) < EPS && fabs(y - p.y) < EPS; 
  }

  void print() const { 
    std::cout << std::fixed << std::setprecision(3) << "(" << x << ", " << y << ")"; 
  }
};

typedef Point Vector;
typedef std::vector<Point> Polygon;

double dot(const Vector& a, const Vector& b) { return a.x * b.x + a.y * b.y; }
double cross(const Vector& a, const Vector& b) { return a.x * b.y - b.x * a.y; }

// 计算三角形面积
double triangle_area(const Point& a, const Point& b, const Point& c) {
  return fabs(cross(b - a, c - a)) / 2.0;
}

// 计算点到直线的距离
double distance_point_to_line(const Point& p, const Point& a, const Point& b) {
  return fabs(cross(b - a, p - a)) / (b - a).length();
}

// 计算两圆的交点
std::vector<Point> circle_circle_intersection(const Point& c1, double r1, 
                                            const Point& c2, double r2) {
  std::vector<Point> result;
  
  double d = (c2 - c1).length();
  if (d > r1 + r2 + EPS || d < fabs(r1 - r2) - EPS || d < EPS) {
    return result; // 无交点或重合
  }
  
  double a = (r1 * r1 - r2 * r2 + d * d) / (2 * d);
  double h = sqrt(r1 * r1 - a * a);
  
  Point p2 = c1 + (c2 - c1) * (a / d);
  
  double offset_x = h * (c2.y - c1.y) / d;
  double offset_y = h * (c2.x - c1.x) / d;
  
  result.emplace_back(p2.x + offset_x, p2.y - offset_y);
  if (h > EPS) {
    result.emplace_back(p2.x - offset_x, p2.y + offset_y);
  }
  
  return result;
}

// 计算外接圆
class Circle {
public:
  Point center;
  double radius;
  Circle(const Point& center = Point(), double radius = 0) 
    : center(center), radius(radius) {}
};

Circle circumcircle(const Point& a, const Point& b, const Point& c) {
  // 计算三角形的外接圆
  double d = 2 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
  
  if (fabs(d) < EPS) {
    return Circle(Point(), 0); // 三点共线
  }
  
  double ux = ((a.x * a.x + a.y * a.y) * (b.y - c.y) + 
               (b.x * b.x + b.y * b.y) * (c.y - a.y) + 
               (c.x * c.x + c.y * c.y) * (a.y - b.y)) / d;
  
  double uy = ((a.x * a.x + a.y * a.y) * (c.x - b.x) + 
               (b.x * b.x + b.y * b.y) * (a.x - c.x) + 
               (c.x * c.x + c.y * c.y) * (b.x - a.x)) / d;
  
  Point center(ux, uy);
  double radius = (center - a).length();
  
  return Circle(center, radius);
}

// 计算内切圆
Circle incircle(const Point& a, const Point& b, const Point& c) {
  double side_a = (b - c).length();
  double side_b = (c - a).length();
  double side_c = (a - b).length();
  double perimeter = side_a + side_b + side_c;
  
  if (perimeter < EPS) {
    return Circle(Point(), 0);
  }
  
  Point center((a.x * side_a + b.x * side_b + c.x * side_c) / perimeter,
               (a.y * side_a + b.y * side_b + c.y * side_c) / perimeter);
  
  double area = triangle_area(a, b, c);
  double radius = 2 * area / perimeter;
  
  return Circle(center, radius);
}

// 德劳内三角化（简单版本）
std::vector<std::vector<Point>> delaunay_triangulation(const std::vector<Point>& points) {
  std::vector<std::vector<Point>> triangles;
  
  if (points.size() < 3) return triangles;
  
  // 简单的三角化：按顺序连接点
  for (size_t i = 0; i < points.size() - 2; i++) {
    for (size_t j = i + 1; j < points.size() - 1; j++) {
      for (size_t k = j + 1; k < points.size(); k++) {
        triangles.push_back({points[i], points[j], points[k]});
      }
    }
  }
  
  return triangles;
}

// 沃罗诺伊图（简化版本，只显示中心点）
void voronoi_diagram(const std::vector<Point>& points) {
  std::cout << "沃罗诺伊图中心点：" << std::endl;
  for (const Point& p : points) {
    p.print(); std::cout << std::endl;
  }
}

// 演示函数
void demo_geometric_calculations() {
  std::cout << "=== 几何计算演示 ===" << std::endl;
  
  // 演示1：三角形计算
  std::cout << "\n1. 三角形计算：" << std::endl;
  Point a(0, 0), b(4, 0), c(2, 3);
  
  std::cout << "三角形顶点："; a.print(); std::cout << ", "; 
  b.print(); std::cout << ", "; c.print(); std::cout << std::endl;
  std::cout << "三角形面积: " << triangle_area(a, b, c) << std::endl;
  
  Circle circum = circumcircle(a, b, c);
  std::cout << "外接圆 - 中心: "; circum.center.print(); 
  std::cout << ", 半径: " << circum.radius << std::endl;
  
  Circle in_circle = incircle(a, b, c);
  std::cout << "内切圆 - 中心: "; in_circle.center.print(); 
  std::cout << ", 半径: " << in_circle.radius << std::endl;
  
  // 演示2：圆与圆的交点
  std::cout << "\n2. 圆与圆的交点：" << std::endl;
  Point center1(0, 0), center2(3, 0);
  double radius1 = 3, radius2 = 2;
  
  std::cout << "圆1 - 中心: "; center1.print(); 
  std::cout << ", 半径: " << radius1 << std::endl;
  std::cout << "圆2 - 中心: "; center2.print(); 
  std::cout << ", 半径: " << radius2 << std::endl;
  
  auto intersections = circle_circle_intersection(center1, radius1, center2, radius2);
  std::cout << "交点数量: " << intersections.size() << std::endl;
  for (size_t i = 0; i < intersections.size(); i++) {
    std::cout << "交点" << (i+1) << ": "; intersections[i].print(); std::cout << std::endl;
  }
  
  // 演示3：德劳内三角化
  std::cout << "\n3. 德劳内三角化：" << std::endl;
  std::vector<Point> points = {{0, 0}, {4, 0}, {2, 3}, {1, 1}, {3, 1}};
  std::cout << "输入点：";
  for (const Point& p : points) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  auto triangles = delaunay_triangulation(points);
  std::cout << "生成的三角形：" << std::endl;
  for (size_t i = 0; i < std::min(triangles.size(), size_t(5)); i++) {
    std::cout << "三角形" << (i+1) << ": ";
    for (const Point& p : triangles[i]) {
      p.print(); std::cout << " ";
    }
    std::cout << std::endl;
  }
  
  // 演示4：沃罗诺伊图
  std::cout << "\n4. 沃罗诺伊图：" << std::endl;
  voronoi_diagram(points);
  
  // 演示5：距离计算
  std::cout << "\n5. 距离计算：" << std::endl;
  Point test_point(2, 2);
  std::cout << "点 "; test_point.print(); 
  std::cout << " 到直线 "; a.print(); std::cout << "-"; b.print(); 
  std::cout << " 的距离: " << distance_point_to_line(test_point, a, b) << std::endl;
}

int main() {
  demo_geometric_calculations();
  return 0;
}