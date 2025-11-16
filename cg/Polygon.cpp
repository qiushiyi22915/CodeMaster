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

bool is_point_in_segment(const Point& p, const Point& a, const Point& b) {
  return (fabs(cross(p - a, b - a)) < EPS && dot(p - a, p - b) <= 0);
}

// 计算多边形面积（鞋带公式）
double polygon_area(const std::vector<Point>& polygon) {
  double area = 0;
  int n = polygon.size();
  for (int i = 0; i < n; i++) {
    Point p1 = polygon[i];
    Point p2 = polygon[(i + 1) % n];
    area += (p1.x * p2.y - p2.x * p1.y);
  }
  return fabs(area) / 2.0;
}

// 计算多边形周长
double polygon_perimeter(const std::vector<Point>& polygon) {
  double perimeter = 0;
  int n = polygon.size();
  for (int i = 0; i < n; i++) {
    perimeter += len(polygon[i], polygon[(i + 1) % n]);
  }
  return perimeter;
}

// 判断多边形是否为凸多边形
bool is_convex_polygon(const std::vector<Point>& polygon) {
  int n = polygon.size();
  if (n < 3) return false;
  
  bool has_positive = false;
  bool has_negative = false;
  
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    int k = (j + 1) % n;
    
    double cross_value = cross(polygon[j], polygon[i], polygon[k]);
    
    if (cross_value > EPS) has_positive = true;
    if (cross_value < -EPS) has_negative = true;
    
    if (has_positive && has_negative) return false;
  }
  
  return true;
}

// 判断点是否在多边形内（射线法）
bool is_point_inside_polygon(const Point& p, const std::vector<Point>& polygon) {
  bool inside = false;
  int n = polygon.size();
  
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    
    // 检查点是否在边界上
    if (is_point_in_segment(p, polygon[i], polygon[j])) {
      return true;
    }
    
    bool in_y = (polygon[i].y > p.y) != (polygon[j].y > p.y);
    if (in_y) {
      double intersection_x = (polygon[j].x - polygon[i].x) * (p.y - polygon[i].y) / 
                             (polygon[j].y - polygon[i].y) + polygon[i].x;
      if (p.x < intersection_x) {
        inside = !inside;
      }
    }
  }
  return inside;
}

// 计算多边形重心
Point polygon_centroid(const std::vector<Point>& polygon) {
  double area_sum = 0;
  Point centroid(0, 0);
  int n = polygon.size();
  
  for (int i = 0; i < n; i++) {
    int j = (i + 1) % n;
    double cross_value = cross(polygon[i], polygon[j], Point(0, 0));
    double triangle_area = cross_value / 2.0;
    
    area_sum += triangle_area;
    centroid.x += (polygon[i].x + polygon[j].x) * triangle_area;
    centroid.y += (polygon[i].y + polygon[j].y) * triangle_area;
  }
  
  if (fabs(area_sum) < EPS) {
    // 退化情况，返回简单平均
    for (const Point& p : polygon) {
      centroid = centroid + p;
    }
    return centroid / n;
  }
  
  centroid.x /= (3.0 * area_sum);
  centroid.y /= (3.0 * area_sum);
  return centroid;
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

// 旋转卡壳算法求最远点对距离
double find_polygon_max_distance(const std::vector<Point>& points) {
  if (points.size() < 2) return -1;
  if (points.size() == 2) return len(points[0], points[1]);

  // 求解凸包
  std::vector<Point> polygon = andrew(points);
  if (polygon.size() < 2) return -1;
  if (polygon.size() == 2) return len(polygon[0], polygon[1]);

  double distance = 0;
  polygon.push_back(polygon.front());
  int n = polygon.size() - 1;
  
  for (int i = 0, j = i + 1; i < n; i++) {
    while (cross(polygon[j], polygon[i], polygon[i + 1]) < 
           cross(polygon[j + 1], polygon[i], polygon[i + 1])) {
      j = (j + 1) % n;
    }
    distance = std::max(distance, std::max(len(polygon[j], polygon[i]), 
                                          len(polygon[j], polygon[i + 1])));
  }
  return distance;
}

// 最小外接矩形算法
std::vector<Point> find_min_rectangle(const std::vector<Point>& points) {
  if (points.size() < 3) return points;

  int a = 2, b = 2, c;
  double area = 1e10;
  std::vector<Point> p(4);

  // 求解凸包
  std::vector<Point> polygon = andrew(points);
  polygon.push_back(polygon.front());
  
  int n = polygon.size() - 1;
  for (int i = 0; i < n; i++) {
    while (dot(polygon[a], polygon[i], polygon[i + 1]) < 
           dot(polygon[a + 1], polygon[i], polygon[i + 1])) {
      a = (a + 1) % n;
    }
    while (cross(polygon[b], polygon[i], polygon[i + 1]) < 
           cross(polygon[b + 1], polygon[i], polygon[i + 1])) {
      b = (b + 1) % n;
    }
    if (i == 0) c = b;
    while (dot(polygon[c], polygon[i + 1], polygon[i]) < 
           dot(polygon[c + 1], polygon[i + 1], polygon[i])) {
      c = (c + 1) % n;
    }

    double d = len(polygon[i], polygon[i + 1]);
    double R = dot(polygon[a], polygon[i], polygon[i + 1]) / d;
    double L = dot(polygon[c], polygon[i + 1], polygon[i]) / d;
    double H = fabs(cross(polygon[b], polygon[i], polygon[i + 1])) / d;

    if ((L + R - d) * H < area) {
      area = (L + R - d) * H;
      p[0] = polygon[i + 1] + (polygon[i] - polygon[i + 1]) * L / d;
      p[1] = polygon[i] + (polygon[i + 1] - polygon[i]) * R / d;
      p[2] = p[1] + rotate((polygon[i + 1] - polygon[i]), M_PI_2) * H / d;
      p[3] = p[0] + rotate((polygon[i + 1] - polygon[i]), M_PI_2) * H / d;
    }
  }
  std::cout << "最小外接矩形面积: " << area << std::endl;
  return p;
}

// 判断多边形是否为简单多边形（无自相交）
bool is_simple_polygon(const std::vector<Point>& polygon) {
  int n = polygon.size();
  if (n < 3) return false;
  
  for (int i = 0; i < n; i++) {
    int next_i = (i + 1) % n;
    for (int j = i + 2; j < n; j++) {
      int next_j = (j + 1) % n;
      
      // 跳过相邻边和首尾相连的情况
      if (j == next_i || (i == 0 && next_j == n - 1)) continue;
      
      // 检查两条线段是否相交
      Vector a1 = polygon[next_i] - polygon[i];
      Vector a2 = polygon[next_j] - polygon[j];
      
      double c1 = cross(polygon[j] - polygon[i], a1);
      double c2 = cross(polygon[next_j] - polygon[i], a1);
      double c3 = cross(polygon[i] - polygon[j], a2);
      double c4 = cross(polygon[next_i] - polygon[j], a2);
      
      if ((c1 * c2 < -EPS) && (c3 * c4 < -EPS)) {
        return false; // 发现自相交
      }
    }
  }
  return true;
}

// 计算多边形的直径（最远点对距离）
double polygon_diameter(const std::vector<Point>& polygon) {
  if (polygon.size() < 2) return 0;
  if (polygon.size() == 2) return len(polygon[0], polygon[1]);
  
  double max_dist = 0;
  int n = polygon.size();
  
  for (int i = 0; i < n; i++) {
    for (int j = i + 1; j < n; j++) {
      max_dist = std::max(max_dist, len(polygon[i], polygon[j]));
    }
  }
  return max_dist;
}

// 测试函数
void test_polygon_analysis() {
  std::cout << "=== 多边形分析测试 ===" << std::endl;
  
  // 测试用例1：简单四边形
  std::cout << "\n1. 简单四边形测试：" << std::endl;
  Polygon quad1 = {{0, 0}, {4, 0}, {4, 3}, {0, 3}};
  
  std::cout << "顶点：";
  for (const Point& p : quad1) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  std::cout << "面积: " << polygon_area(quad1) << std::endl;
  std::cout << "周长: " << polygon_perimeter(quad1) << std::endl;
  std::cout << "是否为凸多边形: " << std::boolalpha << is_convex_polygon(quad1) << std::endl;
  std::cout << "是否为简单多边形: " << std::boolalpha << is_simple_polygon(quad1) << std::endl;
  
  Point centroid1 = polygon_centroid(quad1);
  std::cout << "重心: "; centroid1.print(); std::cout << std::endl;
  std::cout << "直径: " << polygon_diameter(quad1) << std::endl;
  
  // 测试用例2：凹多边形
  std::cout << "\n2. 凹多边形测试：" << std::endl;
  Polygon concave = {{0, 0}, {4, 0}, {2, 1}, {4, 3}, {0, 3}};
  
  std::cout << "顶点：";
  for (const Point& p : concave) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  std::cout << "面积: " << polygon_area(concave) << std::endl;
  std::cout << "周长: " << polygon_perimeter(concave) << std::endl;
  std::cout << "是否为凸多边形: " << std::boolalpha << is_convex_polygon(concave) << std::endl;
  std::cout << "是否为简单多边形: " << std::boolalpha << is_simple_polygon(concave) << std::endl;
  
  Point centroid2 = polygon_centroid(concave);
  std::cout << "重心: "; centroid2.print(); std::cout << std::endl;
  
  // 测试用例3：点在多边形内判断
  std::cout << "\n3. 点在多边形内判断测试：" << std::endl;
  Point test_point1(2, 1.5);  // 在四边形内
  Point test_point2(5, 1.5);  // 在四边形外
  Point test_point3(0, 0);    // 在边界上
  
  std::cout << "点 "; test_point1.print(); 
  std::cout << " 在四边形内: " << std::boolalpha << is_point_inside_polygon(test_point1, quad1) << std::endl;
  std::cout << "点 "; test_point2.print(); 
  std::cout << " 在四边形内: " << std::boolalpha << is_point_inside_polygon(test_point2, quad1) << std::endl;
  std::cout << "点 "; test_point3.print(); 
  std::cout << " 在四边形内: " << std::boolalpha << is_point_inside_polygon(test_point3, quad1) << std::endl;
  
  // 测试用例4：复杂点集
  std::cout << "\n4. 复杂点集测试：" << std::endl;
  std::vector<Point> points{{3, 3}, {3, 8}, {-2, 3}, {-6, 7}, {-8, 1}, {-3, -5}, {3, -2}, {7, -2}, {7, -5}};
  
  std::cout << "原始点数: " << points.size() << std::endl;
  std::cout << "最远点对距离: " << find_polygon_max_distance(points) << std::endl;
  
  std::vector<Point> rectangle = find_min_rectangle(points);
  std::cout << "最小外接矩形顶点：" << std::endl;
  for (auto p : rectangle) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  // 测试用例5：三角形
  std::cout << "\n5. 三角形测试：" << std::endl;
  Polygon triangle = {{0, 0}, {4, 0}, {2, 3}};
  
  std::cout << "顶点：";
  for (const Point& p : triangle) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  std::cout << "面积: " << polygon_area(triangle) << std::endl;
  std::cout << "周长: " << polygon_perimeter(triangle) << std::endl;
  std::cout << "是否为凸多边形: " << std::boolalpha << is_convex_polygon(triangle) << std::endl;
  
  Point centroid3 = polygon_centroid(triangle);
  std::cout << "重心: "; centroid3.print(); std::cout << std::endl;
  
  // 测试用例6：自相交多边形
  std::cout << "\n6. 自相交多边形测试：" << std::endl;
  Polygon self_intersecting = {{0, 0}, {4, 4}, {4, 0}, {0, 4}};
  
  std::cout << "顶点：";
  for (const Point& p : self_intersecting) {
    p.print(); std::cout << " ";
  }
  std::cout << std::endl;
  
  std::cout << "是否为简单多边形: " << std::boolalpha << is_simple_polygon(self_intersecting) << std::endl;
  std::cout << "面积: " << polygon_area(self_intersecting) << std::endl; // 自相交多边形的"面积"可能无意义
}

int main() {
  test_polygon_analysis();
  return 0;
}