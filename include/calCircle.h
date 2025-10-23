#pragma once
#include <iostream>
#include <cmath>
#include <vector>

using namespace std;

// 三维点结构体
struct Point3D {
    double x, y, z;
    Point3D(double _x = 0, double _y = 0, double _z = 0) : x(_x), y(_y), z(_z) {}

    // 向量减法
    Point3D operator-(const Point3D& other) const {
        return Point3D(x - other.x, y - other.y, z - other.z);
    }
    
    // 向量加法
    Point3D operator+(const Point3D& other) const {
        return Point3D(x + other.x, y + other.y, z + other.z);
    }

    // 向量乘法
    Point3D operator*(const double& other) const {
        return Point3D(x * other, y * other, z * other);
    }
    
    // 向量点积
    double dot(const Point3D& other) const {
        return x * other.x + y * other.y + z * other.z;
    }
    
    // 向量长度
    double length() const {
        return sqrt(x*x + y*y + z*z);
    }
    
    // 归一化向量
    Point3D normalized() const {
        double len = length();
        if (len < 1e-10) throw runtime_error("零向量不能归一化");
        return Point3D(x/len, y/len, z/len);
    }
};

// 平面方程结构体: Ax + By + Cz = D
struct circlePlan {
    double A, B, C, D;
};

// 计算两点之间的向量
Point3D vectorBetweenPoints(const Point3D& p1, const Point3D& p2) {
    return Point3D(p2.x - p1.x, p2.y - p1.y, p2.z - p1.z);
}

// 计算向量的点积
double dotProduct(const Point3D& v1, const Point3D& v2) {
    return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
}

// 计算向量的叉积
Point3D crossProduct(const Point3D& v1, const Point3D& v2) {
    return Point3D(
        v1.y * v2.z - v1.z * v2.y,
        v1.z * v2.x - v1.x * v2.z,
        v1.x * v2.y - v1.y * v2.x
    );
}

// 计算向量的长度
double vectorLength(const Point3D& v) {
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

// 检查三点是否共线
bool arePointsColinear(const Point3D& p1, const Point3D& p2, const Point3D& p3) {
    Point3D v1 = vectorBetweenPoints(p1, p2);
    Point3D v2 = vectorBetweenPoints(p1, p3);
    Point3D cross = crossProduct(v1, v2);
    return (vectorLength(cross) < 1e-10); // 使用小的阈值处理浮点误差
}

// 计算三点确定的平面方程
circlePlan planeFromThreePoints(const Point3D& p1, const Point3D& p2, const Point3D& p3) {
    Point3D v1 = vectorBetweenPoints(p1, p2);
    Point3D v2 = vectorBetweenPoints(p1, p3);
    Point3D normal = crossProduct(v1, v2);
    
    circlePlan plane;
    plane.A = normal.x;
    plane.B = normal.y;
    plane.C = normal.z;
    plane.D = normal.x * p1.x + normal.y * p1.y + normal.z * p1.z;
    
    return plane;
}

// 计算两点连线的垂直平分面
circlePlan perpendicularBisectorPlane(const Point3D& p1, const Point3D& p2) {
    Point3D midPoint((p1.x + p2.x) / 2, (p1.y + p2.y) / 2, (p1.z + p2.z) / 2);
    Point3D normal = vectorBetweenPoints(p1, p2);
    
    circlePlan plane;
    plane.A = normal.x;
    plane.B = normal.y;
    plane.C = normal.z;
    plane.D = normal.x * midPoint.x + normal.y * midPoint.y + normal.z * midPoint.z;
    
    return plane;
}

// 解三元一次方程组 (三个平面方程的交点)
Point3D solveThreePlanes(const circlePlan& p1, const circlePlan& p2, const circlePlan& p3) {
    // 系数矩阵
    double a1 = p1.A, b1 = p1.B, c1 = p1.C, d1 = p1.D;
    double a2 = p2.A, b2 = p2.B, c2 = p2.C, d2 = p2.D;
    double a3 = p3.A, b3 = p3.B, c3 = p3.C, d3 = p3.D;
    
    // 计算行列式
    double det = a1*(b2*c3 - b3*c2) - b1*(a2*c3 - a3*c2) + c1*(a2*b3 - a3*b2);
    
    if (fabs(det) < 1e-10) {
        throw runtime_error("平面没有唯一交点，可能三点共线或平面平行");
    }
    
    // 使用克莱姆法则求解
    double detX = d1*(b2*c3 - b3*c2) - b1*(d2*c3 - d3*c2) + c1*(d2*b3 - d3*b2);
    double detY = a1*(d2*c3 - d3*c2) - d1*(a2*c3 - a3*c2) + c1*(a2*d3 - a3*d2);
    double detZ = a1*(b2*d3 - b3*d2) - b1*(a2*d3 - a3*d2) + d1*(a2*b3 - a3*b2);
    
    return Point3D(detX/det, detY/det, detZ/det);
}

// 计算三个点确定的圆心
Point3D findCircleCenter(const Point3D& p1, const Point3D& p2, const Point3D& p3) {
    // 首先检查三点是否共线
    if (arePointsColinear(p1, p2, p3)) {
        throw runtime_error("三点共线，无法确定唯一圆");
    }
    
    // 计算两个垂直平分面
    circlePlan bisector1 = perpendicularBisectorPlane(p1, p2);
    circlePlan bisector2 = perpendicularBisectorPlane(p2, p3);
    
    // 计算三点所在的平面
    circlePlan plane = planeFromThreePoints(p1, p2, p3);
    
    // 三个平面的交点就是圆心
    return solveThreePlanes(bisector1, bisector2, plane);
}

// 计算点到平面的投影
Point3D projectPointToPlane(const Point3D& point, const circlePlan& plane) {
    // 平面法向量
    Point3D normal(plane.A, plane.B, plane.C);
    normal = normal.normalized();
    
    // 平面上的任意一点 (通过解平面方程得到)
    Point3D planePoint;
    if (fabs(plane.A) > 1e-10) {
        planePoint = Point3D(plane.D/plane.A, 0, 0);
    } else if (fabs(plane.B) > 1e-10) {
        planePoint = Point3D(0, plane.D/plane.B, 0);
    } else {
        planePoint = Point3D(0, 0, plane.D/plane.C);
    }
    
    // 计算投影
    Point3D vec = point - planePoint;
    double distance = vec.dot(normal);
    return point - normal * distance;
}

// 计算圆心角 (返回弧度，范围0-2π)
double calculateCentralAngle(const Point3D& center, const Point3D& refPoint, const Point3D& targetPoint, const circlePlan& circlePlane) {
    // 将参考点和目标点投影到圆平面
    Point3D projRef = projectPointToPlane(refPoint, circlePlane);
    Point3D projTarget = projectPointToPlane(targetPoint, circlePlane);
    
    // 计算相对于圆心的向量
    Point3D vecRef = projRef - center;
    Point3D vecTarget = projTarget - center;
    
    // 计算圆平面的法向量
    Point3D normal(circlePlane.A, circlePlane.B, circlePlane.C);
    normal = normal.normalized();
    
    // 计算参考向量到目标向量的角度
    double dot = vecRef.normalized().dot(vecTarget.normalized());
    dot = max(-1.0, min(1.0, dot)); // 确保在[-1,1]范围内防止数值误差
    double angle = acos(dot);
    
    // 使用叉积确定方向 (顺时针或逆时针)
    Point3D cross = crossProduct(vecRef, vecTarget);
    if (cross.dot(normal) < 0) {
        angle = 2 * M_PI - angle;
    }
    
    return angle;
}