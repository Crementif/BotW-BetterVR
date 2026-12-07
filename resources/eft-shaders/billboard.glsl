// Row 17 is shared by the two views. The view and view-projection matrices
// change during stereo replay and must only be used for projection.
mat3 particleFrame(vec3 centre) {
    vec3 toPlayer = viewRow(17).xyz - centre;
    float distance2 = dot(toPlayer, toPlayer);
    if (!(distance2 > 1e-10 && distance2 < 1e20)) {
        return mat3(1.0);
    }

    vec3 normal = toPlayer * inversesqrt(distance2);
    vec3 right = vec3(normal.z, 0.0, -normal.x);
    if (dot(right, right) < 1e-8) {
        // At the poles pick a world axis, independent of headset roll.
        right = cross(normal, vec3(0.0, 0.0, 1.0));
    }
    right = normalize(right);
    return mat3(right, cross(normal, right), normal);
}
