// mower_logic plan digest — ROS 2 (ament) port, task-278.
//
// WHAT THIS REPLACES
//   The ROS 1 code hashed the mowing plan with CryptoPP:
//     CryptoPP::SHA256 hash;
//     for (path : paths) for (pose_stamped : path.path.poses)
//       hash.Update(reinterpret_cast<const byte *>(&pose_stamped.pose), sizeof(geometry_msgs::Pose));
//     hash.Final(digest);
//     CryptoPP::HexEncoder -> UPPER-CASE hex string. Not a style choice: HexEncoder's second
//     parameter is `bool uppercase = true` (/usr/include/cryptopp/hex.h:25 in the ROS 1 reference
//     image fc4fe13be727…), and the A/B harness in the task's artifacts compares the two hex
//     strings byte for byte, so the case is part of what has to match.
//   That digest is stored in the checkpoint and compared when the mower restarts: if the plan hashes
//   the same, the checkpoint is honoured; if not, the checkpoint is ignored and the area is re-planned
//   from the start. So the digest is not a debug value — a different digest means a lost mowing
//   position.
//
// WHY THE SUBSTITUTION
//   libcrypto++ is not in the pinned ROS 2 dev image (measured: no /usr/include/cryptopp or
//   crypto++ directory, no libcrypto++ deb; `pkg-config libcrypto++` fails) and there is no rosdep
//   key for it in the released set. OpenSSL IS in the image (libssl-dev, /usr/include/openssl/sha.h,
//   FindOpenSSL.cmake). SHA-256 is SHA-256; the substitution is of the library, not of the algorithm.
//
// WHAT IS HELD FIXED, AND WHY THE INPUT BYTES MATTER
//   The hash input is the RAW MEMORY of each geometry_msgs::Pose, sizeof(Pose) bytes, in plan order.
//   That is only stable if the struct layout is stable: Pose is 7 doubles (position.x, y, z, then
//   orientation.x, y, z, w) in both ROS 1 and ROS 2, 56 bytes, no padding, no header. The static
//   asserts below pin that, so a layout change is a compile error rather than a silently different
//   digest.
//
// THE PROOF, AND ITS LIMIT — stated before the build, as agreed
//   Byte-identity is proven by running the SAME pose bytes through BOTH implementations and comparing
//   the hex: the reference implementation (CryptoPP, in the ROS 1 dev image, which has libcrypto++)
//   and this one (OpenSSL, in the pinned ROS 2 image). That is a cross-image A/B on identical input,
//   not an assumption. What it does NOT prove is that the pose BYTES the two lines hash are equal in
//   a live run — that would need the same plan from the same planner on both lines, and the mowing
//   comparison is blocked by the simulation's blade-rpm-0 emergency. See the task's proof plan.

#ifndef MOWER_LOGIC_PLAN_DIGEST_H
#define MOWER_LOGIC_PLAN_DIGEST_H

#include <geometry_msgs/msg/pose.hpp>

#include <openssl/evp.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace mower_logic {

// The layout the digest is defined over. If either ever changes, the digest changes, and that must
// not be discoverable only by someone losing a mowing session.
static_assert(sizeof(geometry_msgs::msg::Pose) == 7 * sizeof(double),
              "the plan digest is defined over 7 doubles per pose; the layout moved");
static_assert(offsetof(geometry_msgs::msg::Pose, position.x) == 0 * sizeof(double), "pose layout: position.x");
static_assert(offsetof(geometry_msgs::msg::Pose, position.y) == 1 * sizeof(double), "pose layout: position.y");
static_assert(offsetof(geometry_msgs::msg::Pose, position.z) == 2 * sizeof(double), "pose layout: position.z");
static_assert(offsetof(geometry_msgs::msg::Pose, orientation.x) == 3 * sizeof(double), "pose layout: orientation.x");
static_assert(offsetof(geometry_msgs::msg::Pose, orientation.y) == 4 * sizeof(double), "pose layout: orientation.y");
static_assert(offsetof(geometry_msgs::msg::Pose, orientation.z) == 5 * sizeof(double), "pose layout: orientation.z");
static_assert(offsetof(geometry_msgs::msg::Pose, orientation.w) == 6 * sizeof(double), "pose layout: orientation.w");

inline std::string sha256Hex(const void* data, size_t len) {
  EVP_MD_CTX* ctx = EVP_MD_CTX_new();
  if (!ctx) {
    return "";
  }
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> guard(ctx, EVP_MD_CTX_free);

  if (EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr) != 1) {
    return "";
  }
  if (EVP_DigestUpdate(ctx, data, len) != 1) {
    return "";
  }
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int digest_len = 0;
  if (EVP_DigestFinal_ex(ctx, digest, &digest_len) != 1) {
    return "";
  }

  // Measured, not assumed: CryptoPP's HexEncoder emits UPPER-CASE hex with no separator (the A/B
  // harness in the epic's task-278 artifacts ran the reference block and this function over the
  // same bytes and the only difference was case). The digest string is a stored, compared value, so
  // the case is part of the contract and is matched here.
  static const char* hex = "0123456789ABCDEF";
  std::string out;
  out.reserve(static_cast<size_t>(digest_len) * 2);
  for (unsigned int i = 0; i < digest_len; i++) {
    out.push_back(hex[digest[i] >> 4]);
    out.push_back(hex[digest[i] & 0x0F]);
  }
  return out;
}

// The plan digest: SHA-256 over the raw bytes of every pose of every path, in plan order, hex
// encoded. Same input, same order, same encoding as the CryptoPP version it replaces.
inline std::string planDigest(const std::vector<geometry_msgs::msg::Pose>& poses) {
  if (poses.empty()) {
    // CryptoPP hashed zero bytes and still produced the empty-input SHA-256; keep that.
    static const unsigned char empty[1] = {0};
    return sha256Hex(empty, 0);
  }
  // The poses are contiguous in the vector and each is the raw struct the reference hashed, so one
  // Update over the whole block is the same byte stream as N Updates.
  return sha256Hex(poses.data(), poses.size() * sizeof(geometry_msgs::msg::Pose));
}

}  // namespace mower_logic

#endif  // MOWER_LOGIC_PLAN_DIGEST_H
