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
typedef std::vector<Point> Polygon;

double dot(const Point& a, const Point& b) { return a.x * b.x + a.y * b.y; }
double dot(const Point& p, const Point& a, const Point& b) {
  Vector u = b - a;
  Vector v = p - a;
  return u.x * v.x + u.y * v.y;
}
double cross(const Vector& a, const Vector& b) { return a.x * b.y - b.x * a.y; }
double cross(const Point& p, const Point& a, const Point& b) {
  Vector u = b - a;
  Vector v = p - a;
  return u.x * v.y - u.y * v.x;
}

double len(const Point& a, const Point& b) { return (a - b).length(); }

Point rotate(const Point& p, double theta) {
  return Point(p.x * cos(theta) - p.y * sin(theta),
               p.x * sin(theta) + p.y * cos(theta));
}

bool is_in_segment(const Point& p, const Point& a, const Point b) {
  return std::abs(cross(p, a, b)) < EPS && dot(p, a, b) >= 0;
}

// 定向包围盒（OBB）
class Box2d {
public:
  Point center;

  double width;   // 竖直边
  double length;  // 水平边
  double half_width;
  double half_length;

  double heading;
  double cos_heading;
  double sin_heading;

  double min_x;
  double min_y;
  double max_x;
  double max_y;
  std::vector<Point> corners;

  Box2d() = default;
  Box2d(const Point& center, double heading, double length, double width)
      : center(center),
        length(length),
        width(width),
        heading(heading),
        cos_heading(cos(heading)),
        sin_heading(sin(heading)),
        half_length(length / 2),
        half_width(width / 2) {
    const double dx1 = cos_heading * half_length;
    const double dy1 = sin_heading * half_length;
    const double dx2 = -sin_heading * half_width;
    const double dy2 = cos_heading * half_width;

    corners.emplace_back(center.x - dx1 - dx2, center.y - dy1 - dy2);  // 0
    corners.emplace_back(center.x + dx1 - dx2, center.y + dy1 - dy2);  // 1
    corners.emplace_back(center.x + dx1 + dx2, center.y + dy1 + dy2);  // 2
    corners.emplace_back(center.x - dx1 + dx2, center.y - dy1 + dy2);  // 3

    min_x = max_x = corners[0].x;
    min_y = max_y = corners[0].y;
    for (size_t i = 1; i < corners.size(); i++) {
      min_x = std::fmin(min_x, corners[i].x);
      max_x = std::fmax(max_x, corners[i].x);
      min_y = std::fmin(min_y, corners[i].y);
      max_y = std::fmax(max_y, corners[i].y);
    }
  }
  
  // 获取面积
  double area() const { return length * width; }
  
  // 获取对角线长度
  double diagonal() const { return sqrt(length * length + width * width); }
  
  // 判断点是否在OBB内
  bool contains(const Point& p) const {
    // 将点转换到OBB的局部坐标系
    Vector local = p - center;
    double local_x = local.x * cos_heading + local.y * sin_heading;
    double local_y = -local.x * sin_heading + local.y * cos_heading;
    
    return fabs(local_x) <= half_length + EPS && fabs(local_y) <= half_width + EPS;
  }
};

// SAT（分离轴定理）检测OBB碰撞
bool sat(const Box2d& vel, const Box2d& obs) {
  // AABB粗检测
  if (vel.min_x > obs.max_x || vel.min_y > obs.max_y || 
      obs.min_x > vel.max_x || obs.min_y > vel.max_y) {
    return false;
  }

  // SAT精检测
  const double shift_x = obs.center.x - vel.center.x;
  const double shift_y = obs.center.y - vel.center.y;

  const double dx1 = vel.cos_heading * vel.half_length;
  const double dy1 = vel.sin_heading * vel.half_length;
  const double dx2 = -vel.sin_heading * vel.half_width;
  const double dy2 = vel.cos_heading * vel.half_width;
  const double dx3 = obs.cos_heading * obs.half_length;
  const double dy3 = obs.sin_heading * obs.half_length;
  const double dx4 = -obs.sin_heading * obs.half_width;
  const double dy4 = obs.cos_heading * obs.half_width;

  return std::abs(shift_x * vel.cos_heading + shift_y * vel.sin_heading) <=
             std::abs(dx3 * vel.cos_heading + dy3 * vel.sin_heading) +
                 std::abs(dx4 * vel.cos_heading + dy4 * vel.sin_heading) +
                 vel.half_length &&
         std::abs(shift_x * vel.sin_heading - shift_y * vel.cos_heading) <=
             std::abs(dx3 * vel.sin_heading - dy3 * vel.cos_heading) +
                 std::abs(dx4 * vel.sin_heading - dy4 * vel.cos_heading) +
                 vel.half_width &&
         std::abs(shift_x * obs.cos_heading + shift_y * obs.sin_heading) <=
             std::abs(dx1 * obs.cos_heading + dy1 * obs.sin_heading) +
                 std::abs(dx2 * obs.cos_heading + dy2 * obs.sin_heading) +
                 obs.half_length &&
         std::abs(shift_x * obs.sin_heading - shift_y * obs.cos_heading) <=
             std::abs(dx1 * obs.sin_heading - dy1 * obs.cos_heading) +
                 std::abs(dx2 * obs.sin_heading - dy2 * obs.cos_heading) + 
                 obs.half_width;
}

// 射线法检测OBB碰撞
bool raycast(const Box2d& vel, const Box2d& obs) {
  int n = vel.corners.size();
  for (int i = 0; i < n; i++) {
    int m = obs.corners.size();
    int intersections = 0;
    for (int j = 0; j < m; j++) {
      Point p1 = obs.corners[j];
      Point p2 = obs.corners[(j + 1) % m];
      if ((vel.corners[i].y > p1.y != vel.corners[i].y > p2.y)) {
        if (is_in_segment(vel.corners[i], p1, p2)) return true;
        double intersection_x =
            (p2.x - p1.x) * (vel.corners[i].y - p1.y) / (p2.y - p1.y) +
            p1.x;
        if (intersection_x > vel.corners[i].x) {
          intersections++;
        }
      }
    }
    if (intersections % 2 == 1) return true;
  }

  return false;
}

// 圆形类
class Circle {
public:
  Point center;
  double radius;
  
  Circle(const Point& center = Point(), double radius = 0) 
    : center(center), radius(radius) {}
    
  bool contains(const Point& p) const {
    return (p - center).length() <= radius + EPS;
  }
  
  double area() const { return M_PI * radius * radius; }
  double circumference() const { return 2 * M_PI * radius; }
};

// 圆与圆的碰撞检测
bool circle_circle_collision(const Circle& c1, const Circle& c2) {
  double distance = (c1.center - c2.center).length();
  return distance <= (c1.radius + c2.radius + EPS);
}

// 圆与OBB的碰撞检测
bool circle_obb_collision(const Circle& circle, const Box2d& box) {
  // 找到圆心到OBB的最近点
  Vector local = circle.center - box.center;
  double local_x = local.x * box.cos_heading + local.y * box.sin_heading;
  double local_y = -local.x * box.sin_heading + local.y * box.cos_heading;
  
  // 将最近点限制在OBB范围内
  local_x = std::max(-box.half_length, std::min(box.half_length, local_x));
  local_y = std::max(-box.half_width, std::min(box.half_width, local_y));
  
  // 转换回世界坐标系
  Point closest_point = box.center + 
    Point(local_x * box.cos_heading - local_y * box.sin_heading,
          local_x * box.sin_heading + local_y * box.cos_heading);
  
  // 计算圆心到最近点的距离
  double distance = (circle.center - closest_point).length();
  return distance <= circle.radius + EPS;
}

// 点与多边形的碰撞检测
bool point_polygon_collision(const Point& point, const Polygon& polygon) {
  bool inside = false;
  int n = polygon.size();
  
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    
    // 检查点是否在边界上
    if (is_in_segment(point, polygon[i], polygon[j])) {
      return true;
    }
    
    bool in_y = (polygon[i].y > point.y) != (polygon[j].y > point.y);
    if (in_y) {
      double intersection_x = (polygon[j].x - polygon[i].x) * 
                             (point.y - polygon[i].y) / 
                             (polygon[j].y - polygon[i].y) + polygon[i].x;
      if (point.x < intersection_x) {
        inside = !inside;
      }
    }
  }
  return inside;
}

// 多边形与多边形的碰撞检测（SAT）
bool polygon_polygon_collision(const Polygon& poly1, const Polygon& poly2) {
  // 获取所有需要测试的分离轴
  std::vector<Vector> axes;
  
  // 添加多边形1的边作为分离轴
  for (size_t i = 0; i < poly1.size(); i++) {
    size_t j = (i + 1) % poly1.size();
    Vector edge = poly1[j] - poly1[i];
    Vector normal(-edge.y, edge.x); // 垂直于边的法向量
    double length = normal.length();
    if (length > EPS) {
      axes.push_back(normal / length);
    }
  }
  
  // 添加多边形2的边作为分离轴
  for (size_t i = 0; i < poly2.size(); i++) {
    size_t j = (i + 1) % poly2.size();
    Vector edge = poly2[j] - poly2[i];
    Vector normal(-edge.y, edge.x);
    double length = normal.length();
    if (length > EPS) {
      axes.push_back(normal / length);
    }
  }
  
  // 对每个分离轴进行投影测试
  for (const Vector& axis : axes) {
    // 投影多边形1
    double min1 = dot(poly1[0], axis);
    double max1 = min1;
    for (const Point& p : poly1) {
      double projection = dot(p, axis);
      min1 = std::min(min1, projection);
      max1 = std::max(max1, projection);
    }
    
    // 投影多边形2
    double min2 = dot(poly2[0], axis);
    double max2 = min2;
    for (const Point& p : poly2) {
      double projection = dot(p, axis);
      min2 = std::min(min2, projection);
      max2 = std::max(max2, projection);
    }
    
    // 检查投影是否重叠
    if (max1 < min2 - EPS || max2 < min1 - EPS) {
      return false; // 发现分离轴，不相交
    }
  }
  
  return true; // 所有轴上都重叠，相交
}

// 计算两个OBB之间的最短距离
double distance_between_obb(const Box2d& box1, const Box2d& box2) {
  if (sat(box1, box2)) return 0; // 相交时距离为0
  
  double min_distance = INFINITY;
  
  // 计算box1的每个顶点到box2的最短距离
  for (const Point& corner : box1.corners) {
    if (box2.contains(corner)) return 0;
    
    // 计算点到矩形的最短距离
    Vector local = corner - box2.center;
    double local_x = local.x * box2.cos_heading + local.y * box2.sin_heading;
    double local_y = -local.x * box2.sin_heading + local.y * box2.cos_heading;
    
    Vector closest_local(
      std::max(-box2.half_length, std::min(box2.half_length, local_x)),
      std::max(-box2.half_width, std::min(box2.half_width, local_y))
    );
    
    Point closest_world = box2.center + 
      Point(closest_local.x * box2.cos_heading - closest_local.y * box2.sin_heading,
            closest_local.x * box2.sin_heading + closest_local.y * box2.cos_heading);
    
    double distance = (corner - closest_world).length();
    min_distance = std::min(min_distance, distance);
  }
  
  // 计算box2的每个顶点到box1的最短距离
  for (const Point& corner : box2.corners) {
    if (box1.contains(corner)) return 0;
    
    Vector local = corner - box1.center;
    double local_x = local.x * box1.cos_heading + local.y * box1.sin_heading;
    double local_y = -local.x * box1.sin_heading + local.y * box1.cos_heading;
    
    Vector closest_local(
      std::max(-box1.half_length, std::min(box1.half_length, local_x)),
      std::max(-box1.half_width, std::min(box1.half_width, local_y))
    );
    
    Point closest_world = box1.center + 
      Point(closest_local.x * box1.cos_heading - closest_local.y * box1.sin_heading,
            closest_local.x * box1.sin_heading + closest_local.y * box1.cos_heading);
    
    double distance = (corner - closest_world).length();
    min_distance = std::min(min_distance, distance);
  }
  
  return min_distance;
}

// 测试函数
void test_collision_detection() {
  std::cout << "=== 碰撞检测测试 ===" << std::endl;
  
  // 测试用例1：OBB与OBB碰撞
  std::cout << "\n1. OBB与OBB碰撞测试：" << std::endl;
  Box2d box1(Point(3, -3), M_PI_2 / 3, 4, 2);
  Box2d box2(Point(4, 1), M_PI_4, 2, 4);
  Box2d box3(Point(10, 10), 0, 3, 2); // 远离的box
  
  std::cout << "Box1中心: "; box1.center.print(); 
  std::cout << ", 方向: " << box1.heading << ", 尺寸: " << box1.length << "x" << box1.width << std::endl;
  std::cout << "Box2中心: "; box2.center.print(); 
  std::cout << ", 方向: " << box2.heading << ", 尺寸: " << box2.length << "x" << box2.width << std::endl;
  std::cout << "Box3中心: "; box3.center.print(); 
  std::cout << ", 方向: " << box3.heading << ", 尺寸: " << box3.length << "x" << box3.width << std::endl;
  
  std::cout << "Box1与Box2碰撞(SAT): " << std::boolalpha << sat(box1, box2) << std::endl;
  std::cout << "Box1与Box2碰撞(Raycast): " << std::boolalpha << raycast(box1, box2) << std::endl;
  std::cout << "Box1与Box3碰撞(SAT): " << std::boolalpha << sat(box1, box3) << std::endl;
  std::cout << "Box1与Box3碰撞(Raycast): " << std::boolalpha << raycast(box1, box3) << std::endl;
  
  std::cout << "Box1与Box2距离: " << distance_between_obb(box1, box2) << std::endl;
  std::cout << "Box1与Box3距离: " << distance_between_obb(box1, box3) << std::endl;
  
  // 测试用例2：圆与圆碰撞
  std::cout << "\n2. 圆与圆碰撞测试：" << std::endl;
  Circle circle1(Point(0, 0), 3);
  Circle circle2(Point(4, 0), 2);
  Circle circle3(Point(10, 0), 2); // 不相交
  
  std::cout << "Circle1中心: "; circle1.center.print(); 
  std::cout << ", 半径: " << circle1.radius << std::endl;
  std::cout << "Circle2中心: "; circle2.center.print(); 
  std::cout << ", 半径: " << circle2.radius << std::endl;
  std::cout << "Circle3中心: "; circle3.center.print(); 
  std::cout << ", 半径: " << circle3.radius << std::endl;
  
  std::cout << "Circle1与Circle2碰撞: " << std::boolalpha << circle_circle_collision(circle1, circle2) << std::endl;
  std::cout << "Circle1与Circle3碰撞: " << std::boolalpha << circle_circle_collision(circle1, circle3) << std::endl;
  
  // 测试用例3：圆与OBB碰撞
  std::cout << "\n3. 圆与OBB碰撞测试：" << std::endl;
  Circle circle4(Point(3, 0), 1);
  Circle circle5(Point(8, 0), 1);
  
  std::cout << "Circle4中心: "; circle4.center.print(); 
  std::cout << ", 半径: " << circle4.radius << std::endl;
  std::cout << "Circle5中心: "; circle5.center.print(); 
  std::cout << ", 半径: " << circle5.radius << std::endl;
  
  std::cout << "Circle4与Box1碰撞: " << std::boolalpha << circle_obb_collision(circle4, box1) << std::endl;
  std::cout << "Circle5与Box1碰撞: " << std::boolalpha << circle_obb_collision(circle5, box1) << std::endl;
  
  // 测试用例4：点与多边形碰撞
  std::cout << "\n4. 点与多边形碰撞测试：" << std::endl;
  Polygon polygon = {{0, 0}, {4, 0}, {4, 3}, {0, 3}};
  Point test_point1(2, 1.5); // 在多边形内
  Point test_point2(5, 1.5); // 在多边形外
  Point test_point3(0, 0);   // 在边界上
  
  std::cout << "多边形顶点：";
  for (const Point& p : polygon) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  std::cout << "点 "; test_point1.print(); 
  std::cout << " 在多边形内: " << std::boolalpha << point_polygon_collision(test_point1, polygon) << std::endl;
  std::cout << "点 "; test_point2.print(); 
  std::cout << " 在多边形内: " << std::boolalpha << point_polygon_collision(test_point2, polygon) << std::endl;
  std::cout << "点 "; test_point3.print(); 
  std::cout << " 在多边形内: " << std::boolalpha << point_polygon_collision(test_point3, polygon) << std::endl;
  
  // 测试用例5：多边形与多边形碰撞
  std::cout << "\n5. 多边形与多边形碰撞测试：" << std::endl;
  Polygon poly1 = {{0, 0}, {4, 0}, {4, 3}, {0, 3}}; // 矩形
  Polygon poly2 = {{2, 1}, {6, 1}, {6, 4}, {2, 4}}; // 相交的矩形
  Polygon poly3 = {{5, 1}, {9, 1}, {9, 4}, {5, 4}}; // 不相交的矩形
  Polygon poly4 = {{1, 1}, {3, 1}, {3, 2}, {1, 2}}; // 内部的矩形
  
  std::cout << "Poly1与Poly2碰撞: " << std::boolalpha << polygon_polygon_collision(poly1, poly2) << std::endl;
  std::cout << "Poly1与Poly3碰撞: " << std::boolalpha << polygon_polygon_collision(poly1, poly3) << std::endl;
  std::cout << "Poly1与Poly4碰撞: " << std::boolalpha << polygon_polygon_collision(poly1, poly4) << std::endl;
  
  // 测试用例6：OBB包含测试
  std::cout << "\n6. OBB包含测试：" << std::endl;
  Point test_point4(3, -3); // box1的中心
  Point test_point5(5, -3); // 可能在box1内
  Point test_point6(10, -3); // 肯定在box1外
  
  std::cout << "点 "; test_point4.print(); 
  std::cout << " 在Box1内: " << std::boolalpha << box1.contains(test_point4) << std::endl;
  std::cout << "点 "; test_point5.print(); 
  std::cout << " 在Box1内: " << std::boolalpha << box1.contains(test_point5) << std::endl;
  std::cout << "点 "; test_point6.print(); 
  std::cout << " 在Box1内: " << std::boolalpha << box1.contains(test_point6) << std::endl;
  
  // 测试用例7：复杂OBB碰撞
  std::cout << "\n7. 复杂OBB碰撞测试：" << std::endl;
  Box2d box4(Point(0, 0), M_PI_4, 4, 2);
  Box2d box5(Point(2, 2), -M_PI_4, 4, 2);
  Box2d box6(Point(5, 0), M_PI / 6, 3, 1);
  
  std::cout << "Box4与Box5碰撞: " << std::boolalpha << sat(box4, box5) << std::endl;
  std::cout << "Box4与Box6碰撞: " << std::boolalpha << sat(box4, box6) << std::endl;
  std::cout << "Box5与Box6碰撞: " << std::boolalpha << sat(box5, box6) << std::endl;
  
  std::cout << "Box4与Box5距离: " << distance_between_obb(box4, box5) << std::endl;
  std::cout << "Box4与Box6距离: " << distance_between_obb(box4, box6) << std::endl;
}

int main() {
  test_collision_detection();
  return 0;
}