#ifndef MATH3D_H
#define MATH3D_H

/* === 3D Vector === */
typedef struct {
    float x;
    float y;
    float z;
} Vec3;



typedef struct {
    float m[3][3];
} Mat3;


/* ==== Qauternion ====  */
// Represents Rotation , q = [w, x , y , z]

typedef struct {
    float w;
    float x;
    float y;
    float z;
} Quat;



/* ==== Vector Operations ====   */
Vec3 vec3_add(Vec3 a, Vec3 b);
Vec3 vec3_sub(Vec3 a, Vec3 b);
Vec3 vec3_scale(Vec3 v, float s);
float vec3_dot(Vec3 a, Vec3 b);
Vec3 vec3_cross(Vec3 a, Vec3 b);
float vec3_norm(Vec3 v);



/* ==== Quaternion Operations ==== */
Quat quat_identity(void);
Quat quat_normalize(Quat q);
Quat quat_mul(Quat q1, Quat q2);
Quat quat_conjugate(Quat q);
Quat quat_from_omega(Vec3 omega, float dt);


/* ===== Matrix Operations ===== */
Vec3 mat3_mul_vec3(Mat3 A, Vec3 v);
Mat3 mat3_inverse(Mat3 A);


/* ==== Gravity helper ==== */
Vec3 quat_rotate_inv(Vec3 v, Quat q);



/*==== Quaternion to euler ===*/

typedef struct {
    float roll, pitch, yaw;
} EulerAngles;


EulerAngles quat_to_euler(Quat q);
Quat quat_integrate(Quat q, Vec3 omega, float dt);
Quat quat_add_scaled(Quat q, Vec3 v, float s);
Vec3 vec3_mul(Vec3 v, float s);


#endif
