#include <cmath>
#include <iostream>
#include <vector>
#include <iomanip>

constexpr double EPS = 1e-6;

// 点
class Point {
public:
  double x, y;
  Point(double x = 0, double y = 0) : x(x), y(y) {}

  Point operator+(const Point& p) const { return Point{x + p.x, y + p.y}; }
  Point operator-(const Point& p) const { return Point{x - p.x, y - p.y}; }
  Point operator*(double a) const { return Point{x * a, y * a}; }
  Point operator/(double a) const { return Point{x / a, y / a}; }

  double lengthSquared() const { return x * x + y * y; }
  double length() const { return sqrt(lengthSquared()); }

  bool operator<(const Point& p) const { return x != p.x ? x < p.x : y < p.y; }
  bool operator==(const Point& p) const {
    return fabs(x - p.x) < EPS && fabs(y - p.y) < EPS;
  }

  void print() const { std::cout << std::fixed << std::setprecision(3) << "(" << x << ", " << y << ")"; }
};
Point operator*(double k, const Point& p) { return Point{p.x * k, p.y * k}; }

bool cmp(const Point& a, const Point& b) { return a.x != b.x ? a.x < b.x : a.y < b.y; }

/****** 向量 ******/
typedef Point Vector;
// 外积、叉积：向量a和向量b所成的平行四边形面积
// 叉积有正负之分，即a×b=-b×a，角度θ是取前者逆时针转到后者的角度
double cross(const Vector& a, const Vector& b) { return a.x * b.y - b.x * a.y; }
// 内积/点积：向量a在向量b的投影乘以向量b的长度
double dot(const Vector& a, const Vector& b) { return a.x * b.x + a.y * b.y; }
// 向量夹角
double theta(const Vector& a, const Vector& b) {
  double length_ab = a.length() * b.length();
  if (length_ab < EPS) return 0;
  double cos_theta = dot(a, b) / length_ab;
  cos_theta = std::max(-1.0, std::min(1.0, cos_theta)); // 防止数值误差
  return std::acos(cos_theta);
}
// 求向量a逆时针旋转角度θ后的向量 (θ是弧度)
Vector rotated_vector(const Vector& a, double theta) {
  return Vector(a.x * std::cos(theta) - a.y * std::sin(theta),
                a.x * std::sin(theta) + a.y * std::cos(theta));
}
// 点绕某点旋转
Vector rotated_vector_no_initial(const Point& a, const Point& b, double theta) {
  Vector v = b - a;
  Vector rotated = rotated_vector(v, theta);
  return a + rotated;
}

// 线段
struct Segment {
  Point p1, p2;
  Segment(const Point& a, const Point& b) : p1(a), p2(b) {}
};

// 直线
typedef Segment Line;

/******点与直线******/
// 判断点是否在直线上
bool point_on_line(const Point& a, const Point& b, const Point& p) {
  Vector v1 = p - a;
  Vector v2 = p - b;
  return fabs(cross(v1, v2)) < EPS;
}

// 判断点是否在线段上
bool point_on_segment(const Point& a, const Point& b, const Point& p) {
  Vector v1 = p - a;
  Vector v2 = p - b;
  return fabs(cross(v1, v2)) < EPS && dot(v1, v2) <= 0;
}

// 计算点到直线的距离
double distance_to_line(const Point& a, const Point& b, const Point& p) {
  if (a == b) {
    Vector v = p - a;
    return v.length();
  }
  Vector v1 = a - p;
  Vector v2 = b - p;
  return fabs(cross(v1, v2)) / (a - b).length();
}

// 计算点到线段的距离
double distance_point_to_segment(const Point& a, const Point& b, const Point& p) {
  Vector ab = b - a;
  Vector ap = p - a;
  Vector bp = p - b;

  if (dot(ab, ap) < 0) return ap.length();
  if (dot(ab, bp) > 0) return bp.length();

  return fabs(cross(ap, ab)) / ab.length();
}

// 点到直线上的投影
Point project_point_on_line(const Point& a, const Point& b, const Point& p) {
  Vector ab = b - a;
  Vector ap = p - a;
  double t = dot(ab, ap) / ab.lengthSquared();
  return a + ab * t;
}

// 点关于直线的映射
Point reflect_point_across_line(const Point& a, const Point& b, const Point& p) {
  Vector q = project_point_on_line(a, b, p);
  return q * 2 - p;
}

// 两直线的交点
Point get_line_intersection(const Point& A, const Point& B, const Point& C, const Point& D) {
  Vector AC = C - A;
  Vector AB = B - A;
  Vector CD = D - C;

  if (fabs(cross(AB, CD)) < EPS)
    throw std::runtime_error("Lines are parallel or coincident");

  double t = cross(AC, CD) / cross(AB, CD);
  return A + AB * t;
}

// 判断线段与直线是否有交点
bool has_intersection_segment_line(const Point& A, const Point& B, const Point& C, const Point& D) {
  Vector AC = C - A;
  Vector AD = D - A;
  Vector BC = C - B;
  Vector BD = D - B;
  double cross_a_cd = cross(AC, AD);
  double cross_b_cd = cross(BC, BD);

  return cross_a_cd * cross_b_cd <= 0;
}

// 判断线段与线段是否有交点
bool has_segments_intersection(const Point& A, const Point& B, const Point& C, const Point& D) {
  Vector AC = C - A;
  Vector AD = D - A;
  Vector BC = C - B;
  Vector BD = D - B;

  double cross_a_cd = cross(AC, AD);
  double cross_b_cd = cross(BC, BD);
  double cross_c_ab = cross(AC, BC);
  double cross_d_ab = cross(AD, BD);

  return !(cross_a_cd * cross_b_cd > 0 || cross_c_ab * cross_d_ab > 0);
}

// 计算两条线段的最短距离
double distance_segments(const Point& A, const Point& B, const Point& C, const Point& D) {
  if (has_segments_intersection(A, B, C, D)) return 0;
  return std::min(
      std::min(distance_point_to_segment(A, B, C), distance_point_to_segment(A, B, D)),
      std::min(distance_point_to_segment(C, D, A), distance_point_to_segment(C, D, B)));
}

// 新增：计算两向量夹角（度数）
double angle_degrees(const Vector& a, const Vector& b) {
  return theta(a, b) * 180.0 / M_PI;
}

// 新增：判断三点是否共线
bool are_collinear(const Point& a, const Point& b, const Point& c) {
  return fabs(cross(b - a, c - a)) < EPS;
}

// 新增：判断点是否在三角形内
bool point_in_triangle(const Point& p, const Point& a, const Point& b, const Point& c) {
  double d1 = cross(p - a, b - a);
  double d2 = cross(p - b, c - b);
  double d3 = cross(p - c, a - c);
  
  bool has_neg = (d1 < 0) || (d2 < 0) || (d3 < 0);
  bool has_pos = (d1 > 0) || (d2 > 0) || (d3 > 0);
  
  return !(has_neg && has_pos);
}

// 圆
class Circle {
public:
  Point c;
  double r;
  Circle(Point c = Point(), double r = 0) : c(c), r(r) {}
  
  bool contains(const Point& p) const {
    return (p - c).length() <= r + EPS;
  }
};

// 新增：圆与直线的交点
std::vector<Point> circle_line_intersection(const Circle& circle, const Point& a, const Point& b) {
  std::vector<Point> result;
  Point center = circle.c;
  double radius = circle.r;
  
  // 将直线平移使圆心在原点
  Point A = a - center;
  Point B = b - center;
  
  // 解直线与圆的交点
  double dx = B.x - A.x;
  double dy = B.y - A.y;
  double dr = sqrt(dx * dx + dy * dy);
  double D = A.x * B.y - B.x * A.y;
  
  double discriminant = radius * radius * dr * dr - D * D;
  
  if (discriminant < -EPS) return result; // 无交点
  
  discriminant = std::max(0.0, discriminant);
  double sqrt_discriminant = sqrt(discriminant);
  
  Point intersection1((D * dy + copysign(1.0, dy) * dx * sqrt_discriminant) / (dr * dr),
                     (-D * dx + fabs(dy) * sqrt_discriminant) / (dr * dr));
  
  Point intersection2((D * dy - copysign(1.0, dy) * dx * sqrt_discriminant) / (dr * dr),
                     (-D * dx - fabs(dy) * sqrt_discriminant) / (dr * dr));
  
  intersection1 = intersection1 + center;
  intersection2 = intersection2 + center;
  
  if (discriminant < EPS) {
    result.push_back(intersection1);
  } else {
    result.push_back(intersection1);
    result.push_back(intersection2);
  }
  
  return result;
}

// 多边形
typedef std::vector<Point> Polygon;

// 测试函数
void test_basic_geometry() {
  std::cout << "=== 基础几何工具测试 ===" << std::endl;
  
  Point A(1, 2);
  Point B(5, 6);
  Point C(3, 4);
  Point D(1, 5);
  Point E(3, 2);
  
  std::cout << "\n1. 点和向量操作：" << std::endl;
  std::cout << "点A: "; A.print(); std::cout << std::endl;
  std::cout << "点B: "; B.print(); std::cout << std::endl;
  std::cout << "A + B: "; (A + B).print(); std::cout << std::endl;
  std::cout << "B - A: "; (B - A).print(); std::cout << std::endl;
  std::cout << "A长度: " << A.length() << std::endl;
  
  Vector v1 = B - A;
  Vector v2 = C - A;
  std::cout << "\n2. 向量运算：" << std::endl;
  std::cout << "向量v1: "; v1.print(); std::cout << std::endl;
  std::cout << "向量v2: "; v2.print(); std::cout << std::endl;
  std::cout << "点积 v1·v2: " << dot(v1, v2) << std::endl;
  std::cout << "叉积 v1×v2: " << cross(v1, v2) << std::endl;
  std::cout << "夹角(弧度): " << theta(v1, v2) << std::endl;
  std::cout << "夹角(度数): " << angle_degrees(v1, v2) << std::endl;
  
  std::cout << "\n3. 点线关系：" << std::endl;
  std::cout << "C是否在线段AB上: " << std::boolalpha << point_on_segment(A, B, C) << std::endl;
  std::cout << "D是否在线段AB上: " << std::boolalpha << point_on_segment(A, B, D) << std::endl;
  std::cout << "C到直线AB距离: " << distance_to_line(A, B, C) << std::endl;
  std::cout << "D到线段AB距离: " << distance_point_to_segment(A, B, D) << std::endl;
  
  std::cout << "\n4. 投影和反射：" << std::endl;
  Point proj = project_point_on_line(A, B, D);
  Point refl = reflect_point_across_line(A, B, D);
  std::cout << "D在AB上的投影: "; proj.print(); std::cout << std::endl;
  std::cout << "D关于AB的反射: "; refl.print(); std::cout << std::endl;
  
  std::cout << "\n5. 线段相交：" << std::endl;
  std::cout << "线段AB与CD是否相交: " << std::boolalpha << has_segments_intersection(A, B, C, D) << std::endl;
  std::cout << "线段AB与DE是否相交: " << std::boolalpha << has_segments_intersection(A, B, D, E) << std::endl;
  std::cout << "线段AB与CD最短距离: " << distance_segments(A, B, C, D) << std::endl;
  
  std::cout << "\n6. 三角形测试：" << std::endl;
  std::cout << "A,B,C是否共线: " << std::boolalpha << are_collinear(A, B, C) << std::endl;
  std::cout << "D是否在三角形ABC内: " << std::boolalpha << point_in_triangle(D, A, B, C) << std::endl;
  std::cout << "E是否在三角形ABC内: " << std::boolalpha << point_in_triangle(E, A, B, C) << std::endl;
  
  std::cout << "\n7. 圆的测试：" << std::endl;
  Circle circle(Point(3, 3), 2);
  std::cout << "圆心: "; circle.c.print(); std::cout << ", 半径: " << circle.r << std::endl;
  std::cout << "C是否在圆内: " << std::boolalpha << circle.contains(C) << std::endl;
  std::cout << "D是否在圆内: " << std::boolalpha << circle.contains(D) << std::endl;
  
  auto intersections = circle_line_intersection(circle, A, B);
  std::cout << "直线AB与圆的交点数量: " << intersections.size() << std::endl;
  for (size_t i = 0; i < intersections.size(); i++) {
    std::cout << "交点" << (i+1) << ": "; intersections[i].print(); std::cout << std::endl;
  }
}

int main() {
  test_basic_geometry();
  return 0;
}