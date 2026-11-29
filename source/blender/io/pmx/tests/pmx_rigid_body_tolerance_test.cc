/* SPDX-FileCopyrightText: 2026 MuAnChen
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup io_pmx
 */

#include "testing/testing.h"

#include "intern/pmx_reader.h"
#include "intern/pmx_types.h"

#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace blender::io::pmx::tests {
namespace {

/* Minimal PMX 2.0 byte stream: empty mesh sections, caller-supplied rigid
 * bodies, no joints. Mirrors the Python import-test synthesis. */
std::vector<uint8_t> pmx_bytes_with_rigid_bodies(
    const std::vector<std::vector<uint8_t>> &rigid_bodies)
{
    std::vector<uint8_t> data;
    const auto append = [&data](const void *bytes, size_t size) {
        const uint8_t *begin = static_cast<const uint8_t *>(bytes);
        data.insert(data.end(), begin, begin + size);
    };
    const auto append_i32 = [&append](int32_t value) { append(&value, sizeof(value)); };
    const auto append_f32 = [&append](float value) { append(&value, sizeof(value)); };
    const auto append_u8 = [&append](uint8_t value) { append(&value, sizeof(value)); };

    append("PMX ", 4);
    append_f32(2.0f);
    append_u8(8); /* Globals count. */
    append_u8(1); /* Encoding: UTF-8. */
    append_u8(0); /* Additional UV vectors. */
    append_u8(1); /* Vertex index size. */
    append_u8(1); /* Texture index size. */
    append_u8(1); /* Material index size. */
    append_u8(1); /* Bone index size. */
    append_u8(1); /* Morph index size. */
    append_u8(1); /* Rigid body index size. */

    for (int i = 0; i < 4; i++) {
        append_i32(0); /* Empty model info strings. */
    }
    for (int i = 0; i < 7; i++) {
        append_i32(0); /* Vertices, faces, textures, materials, bones, morphs, display frames. */
    }

    append_i32(int32_t(rigid_bodies.size()));
    for (const std::vector<uint8_t> &rigid_body : rigid_bodies) {
        data.insert(data.end(), rigid_body.begin(), rigid_body.end());
    }
    append_i32(0); /* No joints. */
    return data;
}

std::vector<uint8_t> rigid_body_bytes(const std::string &name,
                                      const float shape_size[3],
                                      const float position[3],
                                      const float rotation[3],
                                      float mass)
{
    std::vector<uint8_t> data;
    const auto append = [&data](const void *bytes, size_t size) {
        const uint8_t *begin = static_cast<const uint8_t *>(bytes);
        data.insert(data.end(), begin, begin + size);
    };
    const auto append_i32 = [&append](int32_t value) { append(&value, sizeof(value)); };
    const auto append_f32 = [&append](float value) { append(&value, sizeof(value)); };
    const auto append_u8 = [&append](uint8_t value) { append(&value, sizeof(value)); };

    append_i32(int32_t(name.size()));
    data.insert(data.end(), name.begin(), name.end());
    append_i32(0); /* Empty universal name. */
    const int8_t bone_index = -1; /* One byte: bone_idx_size is 1 in this stream. */
    append(&bone_index, sizeof(bone_index));
    append_u8(0); /* Collision group. */
    const uint16_t no_collision_group = 0;
    append(&no_collision_group, sizeof(no_collision_group));
    append_u8(0); /* Sphere. */
    for (int axis = 0; axis < 3; axis++) {
        append_f32(shape_size[axis]);
    }
    for (int axis = 0; axis < 3; axis++) {
        append_f32(position[axis]);
    }
    for (int axis = 0; axis < 3; axis++) {
        append_f32(rotation[axis]);
    }
    append_f32(mass);
    append_f32(0.0f); /* Linear damping. */
    append_f32(0.0f); /* Angular damping. */
    append_f32(0.0f); /* Restitution. */
    append_f32(0.0f); /* Friction. */
    append_u8(0);     /* Bone-follow kinematic. */
    return data;
}

}  // namespace

TEST(PMXRigidBodyTolerance, NonFiniteRotationAndMassAreSanitizedWithWarning)
{
    const float nan = std::nanf("");
    const float shape_size[3] = {1.0f, 1.0f, 1.0f};
    const float position[3] = {0.0f, 0.0f, 0.0f};
    const float rotation[3] = {nan, nan, nan};
    const float mass = nan;

    const std::vector<uint8_t> data = pmx_bytes_with_rigid_bodies(
        {rigid_body_bytes("NanRot", shape_size, position, rotation, mass)});

    PMXModel model = PMXReader::read_from_memory(data.data(), data.size(), "<memory>");

    ASSERT_EQ(model.rigid_bodies.size(), 1);
    for (int axis = 0; axis < 3; axis++) {
        EXPECT_EQ(model.rigid_bodies[0].rot[axis], 0.0f);
    }
    EXPECT_EQ(model.rigid_bodies[0].mass, 1.0f);
    /* Untouched neighbors prove only the non-finite fields were replaced. */
    EXPECT_EQ(model.rigid_bodies[0].shape_size[0], 1.0f);
    EXPECT_EQ(model.rigid_bodies[0].pos[0], 0.0f);
    EXPECT_EQ(model.rigid_bodies[0].friction, 0.0f);

    ASSERT_EQ(model.parse_warnings.size(), 1);
    EXPECT_NE(model.parse_warnings[0].find("Rigid body #1/1 \"NanRot\""), std::string::npos);
    EXPECT_NE(model.parse_warnings[0].find("rotation.x, rotation.y, rotation.z"), std::string::npos);
    EXPECT_NE(model.parse_warnings[0].find("mass"), std::string::npos);
    EXPECT_NE(model.parse_warnings[0].find("replaced with neutral values"), std::string::npos);
}

TEST(PMXRigidBodyTolerance, NonFinitePositionSanitizedAndShapeSizeForwarded)
{
    const float nan = std::nanf("");
    const float inf = std::numeric_limits<float>::infinity();
    const float shape_size[3] = {nan, 1.0f, 1.0f};
    const float position[3] = {1.0f, inf, 3.0f};
    const float rotation[3] = {0.0f, 0.0f, 0.0f};

    const std::vector<uint8_t> data = pmx_bytes_with_rigid_bodies(
        {rigid_body_bytes("NanPos", shape_size, position, rotation, 1.0f)});

    PMXModel model = PMXReader::read_from_memory(data.data(), data.size(), "<memory>");

    ASSERT_EQ(model.rigid_bodies.size(), 1);
    EXPECT_EQ(model.rigid_bodies[0].pos[0], 1.0f);
    EXPECT_EQ(model.rigid_bodies[0].pos[1], 0.0f);
    EXPECT_EQ(model.rigid_bodies[0].pos[2], 3.0f);
    /* shape_size is forwarded untouched: the physics-definition build owns the
     * clamp/normalize-and-warn policy for non-finite dimensions. */
    EXPECT_TRUE(std::isnan(model.rigid_bodies[0].shape_size[0]));

    ASSERT_EQ(model.parse_warnings.size(), 1);
    EXPECT_NE(model.parse_warnings[0].find("Rigid body #1/1 \"NanPos\""), std::string::npos);
    EXPECT_NE(model.parse_warnings[0].find("position.y"), std::string::npos);
    EXPECT_NE(model.parse_warnings[0].find("shape_size forwarded unchanged"), std::string::npos);
}

TEST(PMXRigidBodyTolerance, NonFiniteVertexStillRejected)
{
    std::vector<uint8_t> data;
    const auto append = [&data](const void *bytes, size_t size) {
        const uint8_t *begin = static_cast<const uint8_t *>(bytes);
        data.insert(data.end(), begin, begin + size);
    };
    const auto append_i32 = [&append](int32_t value) { append(&value, sizeof(value)); };
    const auto append_f32 = [&append](float value) { append(&value, sizeof(value)); };
    const auto append_u8 = [&append](uint8_t value) { append(&value, sizeof(value)); };

    append("PMX ", 4);
    append_f32(2.0f);
    append_u8(8);
    append_u8(1);
    append_u8(0);
    for (int i = 0; i < 6; i++) {
        append_u8(1);
    }
    for (int i = 0; i < 4; i++) {
        append_i32(0);
    }
    append_i32(1); /* One vertex... */
    append_f32(std::nanf("")); /* ...whose position.x is NaN: still a hard parse error. */

    EXPECT_THROW(PMXReader::read_from_memory(data.data(), data.size(), "<memory>"),
                 PMXReaderError);
}

}  // namespace blender::io::pmx::tests
