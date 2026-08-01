#include "math3d.h"
#include <math.h>

/* ===== Vector ops ===== */

Vec3 vec3_add(Vec3 a, Vec3 b) {
    return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z};
}

Vec3 vec3_sub(Vec3 a, Vec3 b) {
    return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 vec3_scale(Vec3 v, float s) {
    return (Vec3){v.x * s, v.y * s, v.z * s};
}

float vec3_dot(Vec3 a, Vec3 b) {
    return a.x*b.x + a.y*b.y + a.z*b.z;
}

Vec3 vec3_cross(Vec3 a, Vec3 b) {
    return (Vec3){
        a.y*b.z - a.z*b.y,
        a.z*b.x - a.x*b.z,
        a.x*b.y - a.y*b.x
    };
}

float vec3_norm(Vec3 v) {
    return sqrtf(vec3_dot(v, v));
}


/* ===== Quaternion ops ===== */

Quat quat_identity(void) {
    return (Quat){1.0f, 0.0f, 0.0f, 0.0f};
}

Quat quat_conjugate(Quat q) {
    return (Quat){q.w, -q.x, -q.y, -q.z};
}

Quat quat_normalize(Quat q) {
    float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (n < 1e-6f) return quat_identity();

    return (Quat){
        q.w / n,
        q.x / n,
        q.y / n,
        q.z / n
    };
}

Quat quat_mul(Quat a, Quat b) {
    return (Quat){
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
    };
}


/* ===== Quaternion integration =====
   dq = 0.5 * Omega(ω) * q
*/
Quat quat_from_omega(Vec3 omega, float dt) {
    Quat dq = {
        1.0f,
        0.5f * omega.x * dt,
        0.5f * omega.y * dt,
        0.5f * omega.z * dt
    };

    return quat_normalize(dq);
}




/* Multiply 3x3 matrix with vector */

Vec3 mat3_mul_vec3(Mat3 A, Vec3 v)
{
    Vec3 r;
    r.x = A.m[0][0]*v.x + A.m[0][1]*v.y + A.m[0][2]*v.z;
    r.y = A.m[1][0]*v.x + A.m[1][1]*v.y + A.m[1][2]*v.z;
    r.z = A.m[2][0]*v.x + A.m[2][1]*v.y + A.m[2][2]*v.z;
    return r;
}



/* Inverse of 3x3 matrix */
Mat3 mat3_inverse(Mat3 A)
{
    Mat3 inv;
    float det =
        A.m[0][0]*(A.m[1][1]*A.m[2][2] - A.m[1][2]*A.m[2][1]) -
        A.m[0][1]*(A.m[1][0]*A.m[2][2] - A.m[1][2]*A.m[2][0]) +
        A.m[0][2]*(A.m[1][0]*A.m[2][1] - A.m[1][1]*A.m[2][0]);

    float invdet = 1.0f / det;

    inv.m[0][0] =  (A.m[1][1]*A.m[2][2] - A.m[1][2]*A.m[2][1]) * invdet;
    inv.m[0][1] = -(A.m[0][1]*A.m[2][2] - A.m[0][2]*A.m[2][1]) * invdet;
    inv.m[0][2] =  (A.m[0][1]*A.m[1][2] - A.m[0][2]*A.m[1][1]) * invdet;

    inv.m[1][0] = -(A.m[1][0]*A.m[2][2] - A.m[1][2]*A.m[2][0]) * invdet;
    inv.m[1][1] =  (A.m[0][0]*A.m[2][2] - A.m[0][2]*A.m[2][0]) * invdet;
    inv.m[1][2] = -(A.m[0][0]*A.m[1][2] - A.m[0][2]*A.m[1][0]) * invdet;

    inv.m[2][0] =  (A.m[1][0]*A.m[2][1] - A.m[1][1]*A.m[2][0]) * invdet;
    inv.m[2][1] = -(A.m[0][0]*A.m[2][1] - A.m[0][1]*A.m[2][0]) * invdet;
    inv.m[2][2] =  (A.m[0][0]*A.m[1][1] - A.m[0][1]*A.m[1][0]) * invdet;

    return inv;
}




/* ==== Gravity helper ==== */
Vec3 quat_rotate_inv(Vec3 v, Quat q){
    Vec3 q_v = {q.x,q.y,q.z};

    Vec3 t = vec3_scale(vec3_cross(q_v, v), 2.0f);

    return vec3_add(v, vec3_add(vec3_scale(t, q.w), vec3_cross(q_v, t)));


}





EulerAngles quat_to_euler(Quat q) {
    EulerAngles angles;

    // Roll (x-axis rotation)
    float sinr_cosp = 2 * (q.w * q.x + q.y * q.z);
    float cosr_cosp = 1 - 2 * (q.x * q.x + q.y * q.y);
    angles.roll = atan2f(sinr_cosp, cosr_cosp);

    // Pitch (y-axis rotation)
    float sinp = 2 * (q.w * q.y - q.z * q.x);
    if (fabsf(sinp) >= 1)
        angles.pitch = copysignf(M_PI / 2, sinp); // Use 90 degrees if out of range
    else
        angles.pitch = asinf(sinp);

    // Yaw (z-axis rotation)
    float siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    float cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    angles.yaw = atan2f(siny_cosp, cosy_cosp);

    return angles;
}




Vec3 vec3_mul(Vec3 v, float s) {
    return (Vec3){v.x * s, v.y * s, v.z * s};
}

// 2. Adds a vector to a quaternion (useful for small updates)
Quat quat_add_scaled(Quat q, Vec3 v, float s) {
    Quat dq;
    dq.w = 0; // Pure quaternion
    dq.x = v.x * s;
    dq.y = v.y * s;
    dq.z = v.z * s;

    // q_new = q + 0.5 * dq * q
    Quat update = quat_mul(dq, q);
    return (Quat){
        q.w + 0.5f * update.w,
        q.x + 0.5f * update.x,
        q.y + 0.5f * update.y,
        q.z + 0.5f * update.z
    };
}

// 3. Integrates angular velocity into orientation over time
Quat quat_integrate(Quat q, Vec3 omega, float dt) {
    return quat_add_scaled(q, omega, dt);
}




