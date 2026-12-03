// SPDX-License-Identifier: GPL-3.0-or-later AND LGPL-2.1-or-later
#pragma once
// glibc 2.41 libmvec's vector tanh, one lane: _ZGVbN2v_tanh (2 doubles, the SSE4 variant glibc selects on every CPU
// with SSE4.1; sysdeps/x86_64/fpu/multiarch/svml_d_tanh2_core_sse4.S) and _ZGVbN4v_tanhf (4 floats,
// svml_s_tanhf4_core_sse4.S), re-implemented from the code of libmvec.so.1 (Debian glibc 2.41: _ZGVbN2v_tanh_sse4 at
// 0xdd30, _ZGVbN4v_tanhf_sse4 at 0x1d050) statement by statement. WRF's vectorised loops call them
// (meso_length_scale's blending of the SMS-3DTKE length scales, module_diffusion_em.F:2650-2661). Both are table
// polynomials in |x| without rcpps / rsqrtps (the same on Intel and AMD CPUs):
//   double: the interval from the high word of x, (hi & 0x7ffe0000) - 0x3fbe0000 clamped to [0, 0x760000], >> 10 (one
//   entry per 0x80 bytes); p = C0 + r (C1 + r (C2 + ... + r C10)) with r = |x| + shift, the sign of x ORed in; lanes
//   with (hi & 0x7ffe0000) > 0x7fe00000 (|x| >= 2^1023, Inf, NaN) call the scalar tanh.
//   float: the interval (bits & 0x7ff80000) - 0x3cf80000 clamped to [0, 0x4280000], >> 14 (32 bytes per entry); in
//   double, p = C0 + x (C1 + x (C2 + x C3)) with x = (double)|x|, rounded to float, the sign ORed in; lanes with
//   (bits & 0x7ff80000) > 0x7f000000 call the scalar tanhf.
// The tables are the library's (dumped from libmvec.so.1's .rodata: 0x78ab0 + 0x80 m, words 1 ... 12 of entry m, and
// 0xe6ce0 + 32 m). Every operation is an IEEE operation in the assembly's order (the build has -ffp-contract=off).
// Host and device (the device reads copies of the tables): the CPU builds and the CUDA FP64 / FP32 identity builds
// compute the vector lanes with these, the scalar lanes with cppwrf::libm::tanh (glibc's; its port on the device).
#include <cstdint>
#include <cstring>

#include "core/gpu_runtime.hpp"
#include "core/libm.hpp"

#if defined(CPPWRF_GPUCC)
#define CPPWRF_MVT_ __host__ __device__ __forceinline__
#else
#define CPPWRF_MVT_ inline
#endif

namespace cppwrf::mvec_tanh {
namespace tables {
// _ZGVbN2v_tanh_sse4: 60 intervals x {shift, C0, C1, ..., C10} (IEEE bit patterns)
inline constexpr std::uint64_t kTanhD[60 * 12] = {
    0x0000000000000000ull, 0x0000000000000000ull, 0x3ff0000000000000ull, 0xbd197dead79668d3ull,
    0xbfd555555553af3cull, 0xbe052f7cca134846ull, 0x3fc11111563849d6ull, 0xbeb038623673ffb2ull,
    0xbfab9f685e64022eull, 0xbf2a54e2b28f2207ull, 0x3f97cfb9328a230eull, 0xbf75ca6d61723e02ull,
    0xbfc1000000000000ull, 0x3fc0e6973998da48ull, 0x3fef712eb25c0888ull, 0xbfc09b296f7c1ea9ull,
    0xbfd3dd77541edda7ull, 0x3fb58ffcf4309615ull, 0x3fbd3abe845dcf49ull, 0xbfa791df538c37faull,
    0xbfa4f872f69cd6e8ull, 0x3f9772e49ef6412bull, 0x3f8cbc0807393909ull, 0xbf85f06a30f93319ull,
    0xbfc3000000000000ull, 0x3fc2dc968e6e0d62ull, 0x3fef4e1e606d96dfull, 0xbfc273bd70994ab9ull,
    0xbfd382b548270d2cull, 0x3fb7cd2d582a6b29ull, 0x3fbc1278cccbf0dbull, 0xbfa9c7f5115b86a1ull,
    0xbfa371c21baf618eull, 0x3f9958943f68417eull, 0x3f8930d5cffd4152ull, 0xbf875cf7add31b76ull,
    0xbfc5000000000000ull, 0x3fc4d04783618c71ull, 0x3fef2765af97a4b3ull, 0xbfc443654205fea5ull,
    0xbfd31f2e208a5b97ull, 0x3fb9f235bd339878ull, 0x3fbad0b0dfcca141ull, 0xbfabd1b9600e608eull,
    0xbfa1cebeaf07db58ull, 0x3f9afc9fb1d8efd2ull, 0x3f8573444f1ab502ull, 0xbf8874fbc8f24406ull,
    0xbfc7000000000000ull, 0x3fc6c170259e21f7ull, 0x3feefd17479f7c65ull, 0xbfc609530fe4df8dull,
    0xbfd2b3465d71b4deull, 0x3fbbfd2d34ac509bull, 0x3fb9778c3c16a0feull, 0xbfadac4d9e63c665ull,
    0xbfa0139ccad02d60ull, 0x3f9c5bf43ba6f19dull, 0x3f8190b703350341ull, 0xbf8936606782858aull,
    0xbfc9000000000000ull, 0x3fc8afd7b974fabbull, 0x3feecf47624a5d03ull, 0xbfc7c4c2cb4fde4dull,
    0xbfd23f69cb2c1f9dull, 0x3fbdec5703a03814ull, 0x3fb8095003d0cf15ull, 0xbfaf554b47b10cbbull,
    0xbf9c89743fe7bc1bull, 0x3f9d74725b746e7cull, 0x3f7b2d8afb70b88cull, 0xbf89a0a2883ef6cbull,
    0xbfcb000000000000ull, 0x3fca9b46d2ddc5e3ull, 0x3fee9e0bb72a01a1ull, 0xbfc974fad10c5330ull,
    0xbfd1c40accba4044ull, 0x3fbfbe24e2987853ull, 0x3fb6885b4345e47full, 0xbfb06563d5670584ull,
    0xbf98cd1d620df6e2ull, 0x3f9e44ef3e844d21ull, 0x3f7325fa0148caaeull, 0xbf89b4c8556c2d92ull,
    0xbfcd000000000000ull, 0x3fcc83876ca98e15ull, 0x3fee697b662d07cdull, 0xbfcb194c7ed76acfull,
    0xbfd141a19e419762ull, 0x3fc0b89c64bc7b98ull, 0x3fb4f721150bbfc5ull, 0xbfb105aafab87898ull,
    0xbf94fb3b31248c01ull, 0x3f9ecd31e588709cull, 0x3f664a91a335c105ull, 0xbf89754e32e1e26eull,
    0xbfcf000000000000ull, 0x3fce6864fe55a3d0ull, 0x3fee31aee116b82bull, 0xbfccb114b69e808bull,
    0xbfd0b8ab913ba99dull, 0x3fc1823322bed48aull, 0x3fb35822b7929893ull, 0xbfb18b03cc78d2daull,
    0xbf911ccc3c8d5e5dull, 0x3f9f0dec2d99b12full, 0x3f4a28398b4ebd98ull, 0xbf88e60cb2fab9a4ull,
    0xbfd1000000000000ull, 0x3fd09c744f539be4ull, 0x3fedd823b0400d42ull, 0xbfcefbf7ff305fccull,
    0xbfcfc01dc4f24a41ull, 0x3fc291a2c26d5548ull, 0x3fb0d562e672d188ull, 0xbfb2201ecc119e06ull,
    0xbf8695d50f778d31ull, 0x3f9eec8cfbc031a0ull, 0xbf6030f0a4d3660aull, 0xbf87845288a4aef5ull,
    0xbfd3000000000000ull, 0x3fd275f7e1cf7f63ull, 0x3fed56658f74c9ccull, 0xbfd0ecc045ebd596ull,
    0xbfcd5a4bde179180ull, 0x3fc3c00047d34767ull, 0x3faac7ce84fd609full, 0xbfb288948d2e8b43ull,
    0xbf6d6605aad5a1c0ull, 0x3f9ddb0790848e97ull, 0xbf75fde291bad5b4ull, 0xbf84cea5c52e0a78ull,
    0xbfd5000000000000ull, 0x3fd4470650036407ull, 0x3fecc9a69dfddd48ull, 0xbfd23ded3a37a09full,
    0xbfcad302395d51c1ull, 0x3fc4a8fe3f309c22ull, 0x3fa3d161188aa436ull, 0xbfb288cfe5494e98ull,
    0x3f6c7903eed8d334ull, 0x3f9be023cdfb02f6ull, 0xbf80f8296f2c3a95ull, 0xbf8152df4790049bull,
    0xbfd7000000000000ull, 0x3fd60ef7120502a9ull, 0x3fec32d951e56e6full, 0xbfd370255fc004f8ull,
    0xbfc832f0ebc6bb41ull, 0x3fc54c99a0ff432full, 0x3f99dac0cc283c18ull, 0xbfb227b3896a026dull,
    0x3f84663364e1fb19ull, 0x3f9922d70de07c57ull, 0xbf85c4a4eb6f86bcull, 0xbf7aab61214ffe17ull,
    0xbfd9000000000000ull, 0x3fd7cd3115fc0f16ull, 0x3feb92f96ccc2c5bull, 0xbfd4827320135092ull,
    0xbfc582b15550168aull, 0x3fc5ac3b9a2e4c31ull, 0x3f88fa599fcadafbull, 0xbfb16ec8f5ca169eull,
    0x3f90140efc748bbeull, 0x3f95cfc49c1a28dcull, 0xbf8946ed8b1bf454ull, 0xbf7239e55c1dd50full,
    0xbfdb000000000000ull, 0x3fd9812b3b03f0a5ull, 0x3feaeb08c3c0e84dull, 0xbfd57446b1bc46cfull,
    0xbfc2ca9abc0444adull, 0x3fc5ca95f9460d18ull, 0xbf2c2daa35dd05c3ull, 0xbfb069a516eeb75dull,
    0x3f9512716416fdc7ull, 0x3f921630cb1319a3ull, 0xbf8b76da2ec99526ull, 0xbf63a97474a161e4ull,
    0xbfdd000000000000ull, 0x3fdb2a6c993b829dull, 0x3fea3c0c1fba328cull, 0xbfd6457212f78de0ull,
    0xbfc0129bda380a66ull, 0x3fc5ab77f388fbdeull, 0xbf8822f3a6cadb7cull, 0xbfae4a876370a4bdull,
    0x3f991a89bc3b7710ull, 0x3f8c4a4328204d4bull, 0xbf8c5f921d01ec0bull, 0xbf3ee844c5b79fb8ull,
    0xbfdf000000000000ull, 0x3fdcc88c9902cf45ull, 0x3fe9870845162d1dull, 0xbfd6f62358f73da8ull,
    0xbfbac4345d675fe1ull, 0x3fc5539da8287019ull, 0xbf96e3e0dc04a09full, 0xbfab5ec7147c207dull,
    0x3f9c24166ffa7a58ull, 0x3f8451b907819844ull, 0xbf8c1c6d19191fcbull, 0x3f547372df72e35aull,
    0xbfe1000000000000ull, 0x3fdf20211a36475dull, 0x3fe86e67e6b80ac2ull, 0xbfd7c37c55474d9bull,
    0xbfb2ebf15f3cb036ull, 0x3fc4718c8ef6e3aaull, 0xbfa277f8394e9b07ull, 0xbfa680312ab207e3ull,
    0x3f9edc9a8b57e286ull, 0x3f71b8c5e648eaf6ull, 0xbf89db218356730cull, 0x3f6b05728e6ebc8eull,
    0xbfe3000000000000ull, 0x3fe10af47e0bf610ull, 0x3fe6ec5879f87eeeull, 0xbfd86ad001bfe200ull,
    0xbfa239045b661385ull, 0x3fc2b4572d9cc147ull, 0xbfa99f4f01740705ull, 0xbf9f449c484f4879ull,
    0x3f9f5f42169d7ddeull, 0xbf6111b1ba632a97ull, 0xbf84725fbe5b6e61ull, 0x3f7438a2986cfa9cull,
    0xbfe5000000000000ull, 0x3fe26d76f73233c7ull, 0x3fe56363b5b93937ull, 0xbfd8a2244b27297eull,
    0xbf52ca2f101eef63ull, 0x3fc081bc342243adull, 0xbfae38db4a932344ull, 0xbf91f814d4ae90c6ull,
    0x3f9d056ae193c4f3ull, 0xbf7bd0b502d8f3a0ull, 0xbf7b763f7bb8ae2full, 0x3f76036f42d9ab69ull,
    0xbfe7000000000000ull, 0x3fe3b75f8bcb742dull, 0x3fe3da23bc12369full, 0xbfd8768ff4b46416ull,
    0x3f9d67cb8ad9cb1aull, 0x3fbc168cb7827df4ull, 0xbfb03a2b83c9272eull, 0xbf789feb595297dcull,
    0x3f98bd01b4c335e7ull, 0xbf83badc303d6535ull, 0xbf6c54e7a1c1e3f3ull, 0x3f7408394b7ef3e7ull,
    0xbfe9000000000000ull, 0x3fe4e8d895b010dcull, 0x3fe25652faaf8a73ull, 0xbfd7f6c3a57c444bull,
    0x3fab7866e3f99ebeull, 0x3fb6fa1df47ccd40ull, 0xbfb05508d3741b8eull, 0x3f6c3efdf7bb279cull,
    0x3f9372badd6d3e27ull, 0xbf860fd5ae65f3daull, 0xbf47266ffb07e628ull, 0x3f6f9763992c2a05ull,
    0xbfeb000000000000ull, 0x3fe602609aae7c22ull, 0x3fe0dcbafe191c7full, 0xbfd732028428a9fbull,
    0x3fb2d92389be065bull, 0x3fb1f6a9c8c49993ull, 0xbfaf47c0b50b56eeull, 0x3f85a8edd1356223ull,
    0x3f8be05c5cd1b4faull, 0xbf85a0efe4552f76ull, 0x3f559f2a6a356194ull, 0x3f6576f5e989208dull,
    0xbfed000000000000ull, 0x3fe704bb1b7fcb81ull, 0x3fdee264aad6c40cull, 0xbfd637493ce659f1ull,
    0x3fb6be3a3dee6f4aull, 0x3faa85eb6470ac0full, 0xbfacc0146ea4858dull, 0x3f8f8fb683cddac5ull,
    0x3f819515dee2cb91ull, 0xbf834e45e6af9ea1ull, 0x3f65250f197ca56dull, 0x3f57a766026d036cull,
    0xbfef000000000000ull, 0x3fe7f0e1a4cd846eull, 0x3fdc2d4cc872dc09ull, 0xbfd514a99f92ed53ull,
    0x3fb9846a6cf2f337ull, 0x3fa20896939ab161ull, 0xbfa97e801f31ee0dull, 0x3f92a11f47b82085ull,
    0x3f717d70fe289c34ull, 0xbf7fdcf1d3f6ce2dull, 0x3f69f607e81af6b6ull, 0x3f3f925c80d0f889ull,
    0xbff1000000000000ull, 0x3fe92bfb370d9b71ull, 0x3fd866160e454111ull, 0xbfd33149f3801dbaull,
    0x3fbbdb6d4c949899ull, 0x3f8d6ab2a74b9343ull, 0xbfa404d1047c5d72ull, 0x3f93c47d9accd919ull,
    0xbf41b755642cff1bull, 0xbf74b5301aa1e788ull, 0x3f69a84c5b2a3e68ull, 0xbf3cf47830328c11ull,
    0xbff3000000000000ull, 0x3fea8dbcbc31897aull, 0x3fd3ee730537c8eaull, 0xbfd08a05ad27ce32ull,
    0x3fbc5255406f84b6ull, 0xbf772fa2f633aa5eull, 0xbf99dd8e4c473fc4ull, 0x3f9183c935b6495dull,
    0xbf70471a3a591480ull, 0xbf603ddd4debb9a4ull, 0x3f62591e44d3c17full, 0xbf4c195d3a9b1ab4ull,
    0xbff5000000000000ull, 0x3febad50a4a68bc1ull, 0x3fd01fba72cee1a5ull, 0xbfcbe432f647c4d6ull,
    0x3fbabf92b6e5ac73ull, 0xbf922983aa24e217ull, 0xbf8c72214c14e23aull, 0x3f8acb4d1f388e8bull,
    0xbf740ef8b4a2ee3bull, 0xbf0ea9f30c8dc900ull, 0x3f53cc40d18713aeull, 0xbf4848b86029cba1ull,
    0xbff7000000000000ull, 0x3fec950a3340c8bfull, 0x3fc9e1dffd385423ull, 0xbfc71e2ff88eba23ull,
    0x3fb80aebd07ab5baull, 0xbf98404e27eae6edull, 0xbf772da520b5006eull, 0x3f824c9268af9423ull,
    0xbf722ae76d206ae3ull, 0x3f4b807f56298d5eull, 0x3f3d71027df95d2aull, 0xbf3ebd17676755fbull,
    0xbff9000000000000ull, 0x3fed4e6f464286b0ull, 0x3fc4a45842b7de1eull, 0xbfc2e7885afdd3d0ull,
    0x3fb4dd6dd51d3febull, 0xbf9a05d3adab489cull, 0xbf3459b643b4995cull, 0x3f766b30745f2e3aull,
    0xbf6c2c891e555bdfull, 0x3f5194f30d6c576dull, 0x3ef4dbb43c3132a2ull, 0xbf2e45ebab3c15a0ull,
    0xbffb000000000000ull, 0x3fede1eb5937518full, 0x3fc06129c7c8ebb1ull, 0xbfbe9763041064e1ull,
    0x3fb1a5b9f9113928ull, 0xbf992145039f9afeull, 0x3f66cb116ea49c89ull, 0x3f67f972fdf30001ull,
    0xbf63a7b5975f02f3ull, 0x3f4fde7b8777f4c8ull, 0xbf25918876626ba4ull, 0xbf1495123c991f00ull,
    0xbffd000000000000ull, 0x3fee56b6f3efabfcull, 0x3fb9e3efd94bb9fcull, 0xbfb88bd9760feca7ull,
    0x3fad48a0350b3acfull, 0xbf96cc6a5110f129ull, 0x3f71934687170384ull, 0x3f5407baf73b3df9ull,
    0xbf591b626c0646ddull, 0x3f48b0e1dd283558ull, 0xbf2b322292840d2bull, 0xbe99e4061120c741ull,
    0xbfff000000000000ull, 0x3feeb2dfedd5ec93ull, 0x3fb465a205cfb638ull, 0xbfb3914bf68d39ffull,
    0x3fa7f21a08c5c734ull, 0xbf93da9560ea9960ull, 0x3f73953fec62820eull, 0x3f2749d5e1273e3cull,
    0xbf4d46b0b498ce5aull, 0x3f4153d680e1f4c4ull, 0xbf28477014eca6a2ull, 0x3effac54e07ceb4bull,
    0xc001000000000000ull, 0x3fef1994df724fc8ull, 0x3fac65b1bc0c9d58ull, 0xbfab9937bda747c8ull,
    0x3fa15b42d9ef931cull, 0xbf8eacd8e8507a3cull, 0x3f7263a15721c682ull, 0xbf42a032acdc3b32ull,
    0xbf3431e79b5ad185ull, 0x3f31b51667c7df5eull, 0xbf1f8709579250adull, 0x3f01ed8ed1bf9595ull,
    0xc003000000000000ull, 0x3fef73776b2aa2dbull, 0x3fa16a7fc4d7b900ull, 0xbfa11e03803ad621ull,
    0x3f9609591597297full, 0xbf847e74ed9bbb0cull, 0x3f6bff771725cd65ull, 0xbf491d1ff73c18faull,
    0x3ef53ee467b51dc5ull, 0x3f160135be0d94a0ull, 0xbf0b32cb1d276a40ull, 0x3ef4daf70c12d555ull,
    0xc005000000000000ull, 0x3fefaa7934b75ebdull, 0x3f9545200830a42cull, 0xbf950c46d285f6bcull,
    0x3f8b79f5bfc6513full, 0xbf7a50adad777898ull, 0x3f633a19be8255e3ull, 0xbf44e609bc2557b7ull,
    0x3f1afcbad60eaacdull, 0x3ee80476ac34a8efull, 0xbef278e23de463e9ull, 0x3ee209faf377264dull,
    0xc007000000000000ull, 0x3fefcc04cdbcdc4bull, 0x3f89e87d088d269aull, 0xbf89be6721012b80ull,
    0x3f80f1c13e8d39d3ull, 0xbf7082dbc9602757ull, 0x3f590be9bd4e0a11ull, 0xbf3dcc2bef6d0283ull,
    0x3f1a08065c4a8e85ull, 0xbee528117d0410f3ull, 0xbed0be73a44ff565ull, 0x3ec9b0c11e342e38ull,
    0xc009000000000000ull, 0x3fefe06eb0688212ull, 0x3f7f81bd8876224dull, 0xbf7f62a8c699a963ull,
    0x3f74c31e2b2a6a28ull, 0xbf6470d537f16227ull, 0x3f4faeef61c89673ull, 0xbf33c5e80b349783ull,
    0x3f138f3d31037a6bull, 0xbeeb3c780996ffe3ull, 0x3e9d0c75bc8bfefcull, 0x3eac3865227764d4ull,
    0xc00b000000000000ull, 0x3fefecd6b7ea3128ull, 0x3f73238b786137feull, 0xbf731815acea072eull,
    0x3f6956f0816d5aeeull, 0xbf591a16286c4885ull, 0x3f43b3e3a00c6096ull, 0xbf29441b2a56dec7ull,
    0x3f0a99c3a2e857b6ull, 0xbee61cb034ddc151ull, 0x3eb792bbc76d6107ull, 0x3e761472362a16f0ull,
    0xc00d000000000000ull, 0x3feff45f6d36133aull, 0x3f673cec093032deull, 0xbf67347a7cd844d5ull,
    0x3f5eda25530355dbull, 0xbf4ead3bbabc1ba9ull, 0x3f3842e61cd35432ull, 0xbf1f9ab7fd1a3dddull,
    0x3f0136c154ea3dedull, 0xbedf12807f721e66ull, 0x3eb5b53687ad5112ull, 0xbe801e90fbfed147ull,
    0xc00f000000000000ull, 0x3feff8f21cdaaa62ull, 0x3f5c3470628813f2ull, 0xbf5c2e38ac6ff8d2ull,
    0x3f52c13234626f43ull, 0xbf42b0a47df47bb4ull, 0x3f2db2889e32fbfdull, 0xbf1385fbd54c5a55ull,
    0x3ef5afa812c6984eull, 0xbed47097c188a03cull, 0x3eaff2b982f7ee8cull, 0xbe828ec5b57d424dull,
    0xc011000000000000ull, 0x3feffcaac3f20e65ull, 0x3f4aa87cf664754cull, 0xbf4aa5b62919e224ull,
    0x3f41c01b53b0b312ull, 0xbf31b8b54d091751ull, 0x3f1c431305954eccull, 0xbf02b7dead0d44e6ull,
    0x3ee51c6eff109ea9ull, 0xbec48cfb08072d17ull, 0x3ea1585ec59cae34ull, 0xbe78832baf950ba9ull,
    0xc013000000000000ull, 0x3feffec61279a3a4ull, 0x3f339e78281a00eaull, 0xbf339db7b072ad62ull,
    0x3f2a259e658ef4e4ull, 0xbf1a219c312b10baull, 0x3f04e146b4f5f4b7ull, 0xbeebc5f137088210ull,
    0x3ecf96736e300b00ull, 0xbeaf4874840b91ebull, 0x3e8b6ab2b5c8fd3full, 0xbe650bcce62fd2b7ull,
    0xc015000000000000ull, 0x3fefff8c81c6dc33ull, 0x3f1cdf5a2e4d7c69ull, 0xbf1cdef1f9be63beull,
    0x3f133ec10c83aaa0ull, 0xbf033dab325faacbull, 0x3eeec598fa98bad8ull, 0xbed47f1a15ba368eull,
    0x3eb761fbe7d201c1ull, 0xbe974cd75a43bf6bull, 0x3e74b02965bbf8dcull, 0xbe504ef4e3892a66ull,
    0xc017000000000000ull, 0x3fefffd583014825ull, 0x3f053e71416c43caull, 0xbf053e550c7c8cc9ull,
    0x3efc52d0d90d4843ull, 0xbeec523a6adbe142ull, 0x3ed6a73e22d844b3ull, 0xbebe31d10f23acd0ull,
    0x3ea13e14264deab2ull, 0xbe81385abb98edccull, 0x3e5eb9164593e0b6ull, 0xbe387218cfe7772eull,
    0xc019000000000000ull, 0x3feffff05e8d3191ull, 0x3eef42ddfa52b575ull, 0xbeef42ceb54212aaull,
    0x3ee4d7201cbcb853ull, 0xbed4d6f764b66c37ull, 0x3ec0abb806ebde71ull, 0xbea6399cf854f876ull,
    0x3e8964b91728d7c9ull, 0xbe6961a0528444d6ull, 0x3e46ae3b0814ee00ull, 0xbe221b8194dacd16ull,
    0xc01b000000000000ull, 0x3feffffa3ff22708ull, 0x3ed7003552d53503ull, 0xbed7003130c1ab92ull,
    0x3eceaae13b699c45ull, 0xbebeaacb305f3d07ull, 0x3ea8887f5f9c87efull, 0xbe905ad08df8454full,
    0x3e72b068300b703full, 0xbe52af921a71c058ull, 0x3e30b53eaa35300dull, 0xbe0ab60cdad7e22eull,
    0xc01d000000000000ull, 0x3feffffde2760a41ull, 0x3ec0ec4f1ec27e55ull, 0xbec0ec4e005e6eacull,
    0x3eb6906504bc4610ull, 0xbea6905f0d52c8b5ull, 0x3e920d0f5cce152bull, 0xbe7811505b10e753ull,
    0x3e5b811ee4f9b8eeull, 0xbe3b80abc067e840ull, 0x3e1898e394e09335ull, 0xbdf3abb5ba711db7ull,
    0xc01f000000000000ull, 0x3fefffff38c76668ull, 0x3ea8e712e56e1188ull, 0xbea8e7124a650791ull,
    0x3ea09a0b62d8ef94ull, 0xbe909a09c56c2107ull, 0x3e7a900a90a54a6eull, 0xbe61b5557bb449b6ull,
    0x3e443cc74732cdcaull, 0xbe243ca8aa8d6e54ull, 0x3e0219c341e0d1b4ull, 0xbddcf49a10950f13ull,
    0xc021000000000000ull, 0x3fefffffd38c39f0ull, 0x3e8639e2f89493bbull, 0xbe8639e2d9b29562ull,
    0x3e7da2836a1f706eull, 0xbe6da282c6733daeull, 0x3e57b53a278851fdull, 0xbe3f9c4a72536e22ull,
    0x3e220e81fbe19cddull, 0xbe020e8875ada8d8ull, 0x3de07634328384fcull, 0xbdba54078e3c351full,
    0xc023000000000000ull, 0x3feffffff9fbea40ull, 0x3e581056fac28c46ull, 0xbe581056f63a4351ull,
    0x3e500ae49533790aull, 0xbe400ae489acba90ull, 0x3e29ab0d59a1967bull, 0xbe111cb32d6eef2bull,
    0x3df38cbadf396908ull, 0xbdd38cc7b92cecd3ull, 0x3db1d2bbe2705032ull, 0xbd8c8199294e6380ull,
    0xc025000000000000ull, 0x3fefffffff2f9279ull, 0x3e2a0db0d052b148ull, 0xbe2a0db0cfa6ab71ull,
    0x3e215e75d53a3105ull, 0xbe115e75d40aa47full, 0x3dfbca5cdc12ed1cull, 0xbde286e85704fc22ull,
    0x3dc52a8925354517ull, 0xbda52a97ea3f5f4aull, 0x3d834c011a2ac0f7ull, 0xbd5edd05bdcb3a62ull,
    0xc027000000000000ull, 0x3fefffffffe3cad8ull, 0x3dfc3527e43c565full, 0xbdfc3527e420f415ull,
    0x3df2ce1a8d806dadull, 0xbde2ce1a8ddf690aull, 0x3dce169832d8bd68ull, 0xbdb40f0fe853da5bull,
    0x3d96ea8d930d31a1ull, 0xbd76ea9db0d09839ull, 0x3d54e474fd4303a1ull, 0xbd30b526ca2b228aull,
    0xc029000000000000ull, 0x3feffffffffc2eb9ull, 0x3dce8a37a48016c2ull, 0xbdce8a37a479b7d4ull,
    0x3dc45c250cfa9c16ull, 0xbdb45c250d9f8467ull, 0x3da049bb33cbd4e9ull, 0xbd85b7a407c422c1ull,
    0x3d68cf9ced2b3fd5ull, 0xbd48cfae64c352b3ull, 0x3d269eae08690d52ull, 0xbd0216cbeafff5aaull,
    0xc02b000000000000ull, 0x3fefffffffff7bbdull, 0x3da088529889b316ull, 0xbda088529887f4c4ull,
    0x3d960b18bf1df711ull, 0xbd860b18bfd99a48ull, 0x3d71a27e7ca64143ull, 0xbd5783530ea76d91ull,
    0x3d3adcc75cbd2a03ull, 0xbd1adcda46be5f17ull, 0x3cf87d77650be5b8ull, 0xbcd395ae6e74c6d2ull,
    0xc02d000000000000ull, 0x3fefffffffffee19ull, 0x3d71e642bb008f95ull, 0xbd71e642bafeec54ull,
    0x3d67ddae41647741ull, 0xbd57ddae4230f34bull, 0x3d4317c33fae2536ull, 0xbd2975040d3e26b9ull,
    0x3d0d155dcd0f0afbull, 0xbced157247832b20ull, 0x3cca83d70f607c28ull, 0xbca5343952c1e19eull,
    0xc02f000000000000ull, 0x3feffffffffffd93ull, 0x3d436121e2640d76ull, 0xbd436121e26250eaull,
    0x3d39d6d7ca259186ull, 0xbd29d6d7cb0327ceull, 0x3d14abe4dc31244aull, 0xbcfb8fdb82ab6bb7ull,
    0x3cdf7cf757491b60ull, 0xbcbf7d0d833640fbull, 0x3c9cb512f6bdc754ull, 0xbc76f50ab1b0e9baull,
    0xc031000000000000ull, 0x3fefffffffffffe1ull, 0x3cfee00288b99c26ull, 0xbcfee0027d060ee2ull,
    0x3cf4954aa23148a2ull, 0xbce4954b5dad3010ull, 0x3cd07883dd8793bdull, 0xbcb5f5f4bb87adcfull,
    0x3c98f1a905097685ull, 0xbc78f2d585007222ull, 0x3c58a37cc5082b5full, 0xbc33ae7917f94d17ull,
    0xc03287e0c98f84e5ull, 0x3feffffffffffffeull, 0x3cb72071400e6275ull, 0xbcb72071400a9f37ull,
    0x3caed5ec39a77629ull, 0xbc9ed5ec3b530600ull, 0x3c88ab2bfed159deull, 0xbc70721d1220b3fcull,
    0x3c52c96049721fb8ull, 0xbc32c971215735dcull, 0x3c112ef658ab41a9ull, 0xbbeb7b598c6ad3deull,
    0x0000000000000000ull, 0x3ff0000000000000ull, 0x0000000000000000ull, 0x0000000000000000ull,
    0x0000000000000000ull, 0x0000000000000000ull, 0x0000000000000000ull, 0x0000000000000000ull,
    0x0000000000000000ull, 0x0000000000000000ull, 0x0000000000000000ull, 0x0000000000000000ull,
};
// _ZGVbN4v_tanhf_sse4: 134 intervals x {C0, C1, C2, C3} (doubles, IEEE bit patterns)
inline constexpr std::uint64_t kTanhF[134 * 4] = {
    0x0000000000000000ull, 0x3ff00000022c70ebull, 0xbed00e878cffa194ull, 0xbfd551766d0607a9ull,
    0xbe53d60ce3e4c297ull, 0x3ff000024177cf5cull, 0xbf1758bc94a51a25ull, 0xbfd53eae67e0d4f0ull,
    0xbe5a9e47ef32d6feull, 0x3ff00002da983057ull, 0xbf1bd953509e94aaull, 0xbfd53bdb562eedd5ull,
    0xbe6191bbe496d294ull, 0x3ff0000390492017ull, 0xbf20727e814a57ceull, 0xbfd538de060a6f22ull,
    0xbe66dafa2a893a25ull, 0x3ff0000465e08cd1ull, 0xbf2341c765ef91b6ull, 0xbfd535b6841faf9eull,
    0xbe6d5794e361e964ull, 0x3ff000055ee2a0cbull, 0xbf265e6c77e66c8bull, 0xbfd53264ddcceda6ull,
    0xbe729c844d374a6eull, 0x3ff000067f019093ull, 0xbf29cc5348d6dce5ull, 0xbfd52ee92121ed35ull,
    0xbe775aea17eaa872ull, 0x3ff00007ca1d66b8ull, 0xbf2d8f5eb98a2637ull, 0xbfd52b435cdf9128ull,
    0xbe7d04da28c343f0ull, 0x3ff000094443ccf5ull, 0xbf30d5b76c947ae5ull, 0xbfd52773a0776fadull,
    0xbe81dd77a12c51c7ull, 0x3ff0000af1afd2daull, 0xbf331230624c1680ull, 0xbfd52379fc0b61dfull,
    0xbe85d04eeeb3c435ull, 0x3ff0000cd6c9b1f2ull, 0xbf357f0742faddd4ull, 0xbfd51f56806d0e81ull,
    0xbe8a6e289b59681bull, 0x3ff0000ef8268f72ull, 0xbf381e277a1b747aull, 0xbfd51b093f1d6fd4ull,
    0xbe8fcbc40ee9abd5ull, 0x3ff000115a883b6cull, 0xbf3af17ac974b3d9ull, 0xbfd516924a4c549cull,
    0xbe92ffbc60a3f956ull, 0x3ff0001402dced8aull, 0xbf3dfae9390c4801ull, 0xbfd511f1b4d7dc3aull,
    0xbe9690a22f96d5adull, 0x3ff00016f63eff5dull, 0xbf409e2c839605bbull, 0xbfd50d27924bee00ull,
    0xbe9aa56c65e72a73ull, 0x3ff0001a39f4a43eull, 0xbf425bd74c3d6667ull, 0xbfd50833f6e1aba2ull,
    0xbe9f4bd4ff1a83b0ull, 0x3ff0001dd36f9ec2ull, 0xbf44376634149405ull, 0xbfd50316f77edee5ull,
    0xbea3b625387bb079ull, 0x3ff00023e14cfba9ull, 0xbf47392f923218d2ull, 0xbfd4fb1facdeb938ull,
    0xbeaa6e24f543500aull, 0x3ff0002d5c6e8412ull, 0xbf4baf02bd7fdd70ull, 0xbfd4efee6527a7deull,
    0xbeb16e3ebe2157d0ull, 0x3ff00038990fee2full, 0xbf50569481c574cbull, 0xbfd4e419278da2b4ull,
    0xbeb6a7b6723165d4ull, 0x3ff00045cab4158eull, 0xbf531d7c9c849108ull, 0xbfd4d7a0bb33b152ull,
    0xbebd0ee2a8654afdull, 0x3ff00055276f18d6ull, 0xbf562fdba3fb6c6cull, 0xbfd4ca85f1b93db2ull,
    0xbec269d4036a207eull, 0x3ff00066e7da6e4eull, 0xbf5991499fc36b3aull, 0xbfd4bcc9a72283d6ull,
    0xbec7154b6c09cfe1ull, 0x3ff0007b47086b80ull, 0xbf5d455433b4f8f4ull, 0xbfd4ae6cc1bfe145ull,
    0xbecca68cc64a0f8aull, 0x3ff00092827742f7ull, 0xbf60a7bf15a527afull, 0xbfd49f703214084cull,
    0xbed19e68676b241bull, 0x3ff000acda037b26ull, 0xbf62d99f836a02f8ull, 0xbfd48fd4f2b91b28ull,
    0xbed57cf4b0c7aa54ull, 0x3ff000ca8fd9e1a1ull, 0xbf653a014548e686ull, 0xbfd47f9c0844b38full,
    0xbeda012b1b1a41e2ull, 0x3ff000ebe868fdf4ull, 0xbf67ca9427e0a544ull, 0xbfd46ec6812adb37ull,
    0xbedf3eac5bf12194ull, 0x3ff001112a520784ull, 0xbf6a8d01abda4dc4ull, 0xbfd45d55759ffa4aull,
    0xbee2a541bc274267ull, 0x3ff0013a9e5961f2ull, 0xbf6d82ecd080c540ull, 0xbfd44b4a0779c0adull,
    0xbee61d97609a27f4ull, 0x3ff001688f56a3afull, 0xbf7056f8efb683ecull, 0xbfd438a5620f0f74ull,
    0xbeea145429edd370ull, 0x3ff0019b4a242a67ull, 0xbf7207d31ca78d9bull, 0xbfd42568ba16e7cdull,
    0xbeee96370d52680full, 0x3ff001d31d8e4115ull, 0xbf73d4cc11edc094ull, 0xbfd411954d8664e7ull,
    0xbef338c046215ef8ull, 0x3ff00230c32c2ec1ull, 0xbf76bd019bcc5dafull, 0xbfd3f2c7156dc21eull,
    0xbef9b15eae411eaeull, 0x3ff002c2df057a4dull, 0xbf7b08ccd9ac1e30ull, 0xbfd3c7a7a114fed8ull,
    0xbf00e36483c373b3ull, 0x3ff0036f419480d7ull, 0xbf7fd255d1777007ull, 0xbfd39a453911d6ceull,
    0xbf05dfa04dd12059ull, 0x3ff00438b2a03d8dull, 0xbf828f8dbb4a9d10ull, 0xbfd36aab704697d9ull,
    0xbf0bf3e0c647defbull, 0x3ff005221063d36dull, 0xbf857a2cb3c96102ull, 0xbfd338e65bbb4fecull,
    0xbf11a506ed7c9d31ull, 0x3ff0062e4d0ea92aull, 0xbf88ab82c2761af3ull, 0xbfd305028d6bd206ull,
    0xbf1607c0922d9bf1ull, 0x3ff007606c341961ull, 0xbf8c25e6da487bcfull, 0xbfd2cf0d0ee8f7b5ull,
    0xbf1b3a8480a0a16dull, 0x3ff008bb802d02d6ull, 0xbf8feb8ae99fd100ull, 0xbfd297135bd0911bull,
    0xbf20abb9bdb75c65ull, 0x3ff00a42a76d8cd1ull, 0xbf91ff3d752bb9e6ull, 0xbfd25d235c1f88b4ull,
    0xbf243d3254425461ull, 0x3ff00bf909d1795eull, 0xbf94304e04d44942ull, 0xbfd2214b5e61cfa6ull,
    0xbf286070011b61ceull, 0x3ff00de1d5e1627eull, 0xbf9689d5f4163f59ull, 0xbfd1e39a11c3b42cull,
    0xbf2d250b366a79e8ull, 0x3ff010003e134001ull, 0xbf990c9ff91f6f81ull, 0xbfd1a41e80084cdcull,
    0xbf314db5ddc2a30eull, 0x3ff012577608921bull, 0xbf9bb9626875b0c9ull, 0xbfd162e80768a9d0ull,
    0xbf346a6133808864ull, 0x3ff014eaafcc88a3ull, 0xbf9e90bef9bf7419ull, 0xbfd12006545f7fadull,
    0xbf37f180dc3848eaull, 0x3ff017bd19147861ull, 0xbfa0c9a14c702e07ull, 0xbfd0db895b650092ull,
    0xbf3bec6aac6d7635ull, 0x3ff01ad1d884e719ull, 0xbfa260b2a1b1434aull, 0xbfd09581529e93d6ull,
    0xbf4164e26167882bull, 0x3ff01fef14b62b81ull, 0xbfa4eb014538aa42ull, 0xbfd029d36feaf41full,
    0xbf46f6fff4e53dc8ull, 0x3ff027cbb51cbba0ull, 0xbfa89dec9fec112eull, 0xbfcf2a99464d0db4ull,
    0xbf4dcc9c4f66a4d9ull, 0x3ff030e7cfccd583ull, 0xbfacaa3b95814081ull, 0xbfcdf78f156be7cfull,
    0xbf5308ed74e5c7a6ull, 0x3ff03b5986412ecbull, 0xbfb087eba88dcc3full, 0xbfccbb9bd134862full,
    0xbf57fa23c00df4b5ull, 0x3ff0473558a1bcc0ull, 0xbfb2e702bc6360efull, 0xbfcb77d546379288ull,
    0xbf5dd12971557f71ull, 0x3ff0548ddf5000a8ull, 0xbfb571b63da186e1ull, 0xbfca2d5202605148ull,
    0xbf6252b1ad5d4f17ull, 0x3ff063738a910bf7ull, 0xbfb8270c8e6b601bull, 0xbfc8dd27d950a07eull,
    0xbf66470c91730cfcull, 0x3ff073f468fcf331ull, 0xbfbb05c2952191e4ull, 0xbfc7886a770de2bdull,
    0xbf6ad114ac8e98ecull, 0x3ff0861bf53e5226ull, 0xbfbe0c4f9b461507ull, 0xbfc6302a037cde3aull,
    0xbf6ffbde2a6c2af8ull, 0x3ff099f2eb8e7da3ull, 0xbfc09c74d192ddf0ull, 0xbfc4d571d8e3079full,
    0xbf72e8fdc0b952aaull, 0x3ff0af7f273c9533ull, 0xbfc244c512736f10ull, 0xbfc379474f58b902ull,
    0xbf762eabaf17395bull, 0x3ff0c6c3886f63fbull, 0xbfc3fdf9918ea12aull, 0xbfc21ca89ecab895ull,
    0xbf79d387ce5b2baeull, 0x3ff0dfbfe2346376ull, 0xbfc5c6da43602620ull, 0xbfc0c08bd8db6631ull,
    0xbf7ddba8e8da9060ull, 0x3ff0fa70f0d1b464ull, 0xbfc79e18d92baa7cull, 0xbfbecbbbf74c2669ull,
    0xbf81254e76ea25daull, 0x3ff116d05835ebd0ull, 0xbfc982539e2ed224ull, 0xbfbc1b043c350159ull,
    0xbf8391acba863403ull, 0x3ff134d4aa477fe2ull, 0xbfcb7218609feafbull, 0xbfb970a16cb88329ull,
    0xbf87935088e48e8bull, 0x3ff1649892ad7dd3ull, 0xbfce6971dde75409ull, 0xbfb58291e88cb251ull,
    0xbf8db3a62c325325ull, 0x3ff1a9c900c6deeaull, 0xbfd13dbc65b0e08eull, 0xbfb06696f62696d1ull,
    0xbf92583699f2e27aull, 0x3ff1f451b85aa9f0ull, 0xbfd34fd5f8288180ull, 0xbfa6fb692825b683ull,
    0xbf9641c26e673d6full, 0x3ff24364da5e2b07ull, 0xbfd564a5a5ef5890ull, 0xbf9b43712011a982ull,
    0xbf9a901038ec2f39ull, 0x3ff2961356dffebaull, 0xbfd775ebb17198c7ull, 0xbf833b1a926cd462ull,
    0xbf9f396a6a461b91ull, 0x3ff2eb53baef534bull, 0xbfd97dabf8ad8bbdull, 0x3f7b8f6a3e0f8837ull,
    0xbfa21878590f8baaull, 0x3ff34209790236e1ull, 0xbfdb764c0e71becbull, 0x3f962fe0c03f84c0ull,
    0xbfa4b36b9ad27eccull, 0x3ff3990c5b12fc16ull, 0xbfdd5aabb0d01390ull, 0x3fa21daf5ca162dbull,
    0xbfa7645e4d7bf28bull, 0x3ff3ef2fd51c0d9full, 0xbfdf26377e1b686eull, 0x3fa8803e756ee812ull,
    0xbfaa210925c64413ull, 0x3ff44349f897d8e7ull, 0xbfe06a7b02c6d8e2ull, 0x3fae3f194734f5d0ull,
    0xbfacde48f8a19bbbull, 0x3ff49439d5466582ull, 0xbfe131c7c1063ddcull, 0x3fb1adeec36ad805ull,
    0xbfaf905d8f585680ull, 0x3ff4e0ed1fd27f99ull, 0xbfe1e7a859dc1d3dull, 0x3fb3ed018e4642a1ull,
    0xbfb11595104160baull, 0x3ff528650340490bull, 0xbfe28b14b40bc974ull, 0x3fb5df49f5baf6d7ull,
    0xbfb2513a97344ba4ull, 0x3ff569ba0db5ee14ull, 0xbfe31b53a8b67b20ull, 0x3fb787f297bb0544ull,
    0xbfb37512e848fafaull, 0x3ff5a41f33b403c8ull, 0xbfe397f6ea9a58a5ull, 0x3fb8eaa9ff25ca06ull,
    0xbfb47b3e603afc5dull, 0x3ff5d6e3ede40487ull, 0xbfe400d5bca6d631ull, 0x3fba0b830ed567feull,
    0xbfb5bbfe8ac90496ull, 0x3ff612ba70107e95ull, 0xbfe477eaf1fa7693ull, 0x3fbb4784b7c08a95ull,
    0xbfb6d5d940743939ull, 0x3ff644a8748f70ceull, 0xbfe4d646ab07ea37ull, 0x3fbc354f4e1d5292ull,
    0xbfb7223d19e4f3d1ull, 0x3ff6518feb42b7faull, 0xbfe4ed86cb87498cull, 0x3fbc6d29f28cca9bull,
    0xbfb6878652ff6312ull, 0x3ff63948c302d040ull, 0xbfe4c4e2e7904e17ull, 0x3fbc127356ca1abeull,
    0xbfb4f5d18b0c91d6ull, 0x3ff5fd27eb7dd0b8ull, 0xbfe464e01a2b2fc6ull, 0x3fbb460547674a30ull,
    0xbfb26642fa16a685ull, 0x3ff59f9bede1c95aull, 0xbfe3d67920c8fbeaull, 0x3fba24f6a8d3cbc1ull,
    0xbfadb5294794f097ull, 0x3ff523ea7b9cf453ull, 0xbfe322a8b55e35dbull, 0x3fb8c8673b1b3e37ull,
    0xbfa4b7d661965c6aull, 0x3ff48de3e2ce3122ull, 0xbfe251fed1a7f445ull, 0x3fb745699fcabdb9ull,
    0xbf93e60456e4ee1dull, 0x3ff3e1a14e628a59ull, 0xbfe16c5ab660e876ull, 0x3fb5ad33aa8c188full,
    0x3f738c17c47c7961ull, 0x3ff3234dde3bd146ull, 0xbfe078c0d77a9d3bull, 0x3fb40d74b3e276b8ull,
    0x3fa0474becc689c7ull, 0x3ff256fb4fa7d18aull, 0xbfdefa8e3fb285e2ull, 0x3fb270c007493d59ull,
    0x3faf5bd51e479bdcull, 0x3ff18081d0b53bc5ull, 0xbfdcfe2439bd0c03ull, 0x3fb0defe5a45afddull,
    0x3fb7bd5d2806ea26ull, 0x3ff0a369e35b4440ull, 0xbfdb04bc5c9951e7ull, 0x3faebbbaa9d6deefull,
    0x3fc01be411098dbcull, 0x3fef85bdabc031c1ull, 0xbfd91521375097c2ull, 0x3fabe26f0086d982ull,
    0x3fc481d7ff5776b9ull, 0x3fedc3506c1e7218ull, 0xbfd7349a88da7d4full, 0x3fa936e2dff8e2aeull,
    0x3fc90471f96fa27aull, 0x3fec0451601987a2ull, 0xbfd5671cd4b898dcull, 0x3fa6bb9594603b67ull,
    0x3fcfd8adb9ed944cull, 0x3fe978c073f6809aull, 0xbfd2df7e00bcd5a9ull, 0x3fa3614033d490b2ull,
    0x3fd4846a12afe5a0ull, 0x3fe63a1147d40472ull, 0xbfcfa2268ad34450ull, 0x3f9f150201d9ffe0ull,
    0x3fd9018641f82bebull, 0x3fe33b7c220ffbdcull, 0xbfca4e4187e29c86ull, 0x3f98c30ced19f8f4ull,
    0x3fdd4b8255beb078ull, 0x3fe0858b19d3a49bull, 0xbfc5bc929eace564ull, 0x3f93a083ce57de2bull,
    0x3fe0a8e5e039295cull, 0x3fdc35e1234583feull, 0xbfc1de034e31aeb9ull, 0x3f8efdebb3471bdcull,
    0x3fe2851b603cb2a5ull, 0x3fd7f4a44abbb286ull, 0xbfbd3eeb67087de7ull, 0x3f8864f38329e8bdull,
    0x3fe437dbe3c34ac1ull, 0x3fd43f6f789441b5ull, 0xbfb7d92e7901b9a4ull, 0x3f8327ed342308e1ull,
    0x3fe5c0977766d55cull, 0x3fd10b42a764d8f9ull, 0xbfb3633351d3d70full, 0x3f7e079e30ff899cull,
    0x3fe7202ce08a88c4ull, 0x3fcc973eb5662b01ull, 0xbfaf70a455f9920bull, 0x3f77812411ce99b6ull,
    0x3fe85879424095b1ull, 0x3fc7e73bd1674d84ull, 0xbfa96f84e4bf333bull, 0x3f72606ddca6e117ull,
    0x3fe96bfe4957f4ddull, 0x3fc3ed4780d25478ull, 0xbfa489c5f9a56b58ull, 0x3f6cb5dc17e9ad2aull,
    0x3fea5d9cb2f41234ull, 0x3fc091a758374dcfull, 0xbfa08e436d4b5ce0ull, 0x3f666997ad53e6b7ull,
    0x3feb3060342cb850ull, 0x3fbb7d30bbc7dc1bull, 0xbf9aa6ba3443d9e3ull, 0x3f617ca764b7850bull,
    0x3febe759a6a0c7b8ull, 0x3fb6c10de6a703ffull, 0xbf956c566d8be1f6ull, 0x3f5b46d1a4a59cf8ull,
    0x3fec858494887a04ull, 0x3fb2cc31f543394dull, 0xbf9133477ff69137ull, 0x3f5544482fbb4da5ull,
    0x3fed0db59d0e32e9ull, 0x3faf006baffc6ef4ull, 0xbf8b97146fa2b97aull, 0x3f5093b01f4cdc69ull,
    0x3fedb487c3ec457cull, 0x3fa7390c09d0bd1dull, 0xbf83d9f7c3181106ull, 0x3f46e34a0a3c0e64ull,
    0x3fee5ffcb4e6eb00ull, 0x3f9f4913ed00aadfull, 0xbf79670bd0e59b5cull, 0x3f3bc998ebcaf96dull,
    0x3feedba41e9542feull, 0x3f94f5dd18d9c24dull, 0xbf7034896aa122b9ull, 0x3f30dccb47810b39ull,
    0x3fef33f2882520edull, 0x3f8bf37f2cf553ffull, 0xbf649f6f05a69619ull, 0x3f247623c950aac9ull,
    0x3fef727757751741ull, 0x3f828e67912c4400ull, 0xbf5a2f51a806cc2cull, 0x3f18d35d7687e613ull,
    0x3fef9e6325c5942aull, 0x3f788ab117618f76ull, 0xbf5096eab0b1ea89ull, 0x3f0e1e50ec4435abull,
    0x3fefbd0784049369ull, 0x3f702bbd8294035full, 0xbf44fb55e0f00593ull, 0x3f0244dcd723230aull,
    0x3fefd245e2366a43ull, 0x3f653d82ec088433ull, 0xbf3a7df75e013cb8ull, 0x3ef6298e69f991cdull,
    0x3fefe0eaa508bc69ull, 0x3f5bd0771af3fddaull, 0xbf30b2e1254de571ull, 0x3eeae28b70ec0256ull,
    0x3fefeaf5303d7f96ull, 0x3f5229111365657eull, 0xbf250572d04dfe66ull, 0x3ee04e89bb57c981ull,
    0x3feff1cf52f1cf44ull, 0x3f47a71316147cebull, 0xbf1a6d7604055719ull, 0x3ed3c8047586a85cull,
    0x3feff6770369ef69ull, 0x3f3ebb261180fbf0ull, 0xbf1097754fe19d7full, 0x3ec7feff83bca0a7ull,
    0x3feff99d42371ac4ull, 0x3f33eb2aec271f59ull, 0xbf04cf18e0fc0d79ull, 0x3ebd1bdbd6019be9ull,
    0x3feffbbca32b0d91ull, 0x3f29c41e1615110aull, 0xbefa11f93d9dcb5aull, 0x3eb1a7ca4546f7a7ull,
    0x3feffd298b8e8de2ull, 0x3f20a1c42d523c5bull, 0xbef0507a364afae4ull, 0x3ea56aca17e7cdf4ull,
    0x3feffe1dc82ba5a3ull, 0x3f156e73b90f1769ull, 0xbee4663579d0a09full, 0x3e99faf6fec5d4c1ull,
    0x3feffef8d0bb5e81ull, 0x3f06686da18d39c3ull, 0xbed46bc298073e90ull, 0x3e88e42286b9d0fdull,
    0x3fefff8dbc68ddc7ull, 0x3ef26b2953a80af0ull, 0xbebfc4472d580f83ull, 0x3e72505b4553d19full,
    0x3fefffced1276609ull, 0x3ede1a94c7cc58f5ull, 0xbea8a2c988744e57ull, 0x3e5af30036bbbaf4ull,
    0x3fefffeafe70fcfcull, 0x3ec879175e3549f5ull, 0xbe930e36677d1813ull, 0x3e43d4005b42d48full,
    0x3ff0000000000000ull, 0x0000000000000000ull, 0x0000000000000000ull, 0x0000000000000000ull,
};
}  // namespace tables

namespace detail {
#if defined(CPPWRF_GPUCC)
template <int N>
struct DevTab {
  std::uint64_t v[N];
};
template <int N>
constexpr DevTab<N> dev_tab(const std::uint64_t (&a)[N]) {
  DevTab<N> t{};
  for (int i = 0; i < N; ++i) t.v[i] = a[i];
  return t;
}
static __device__ const DevTab<60 * 12> kTanhDDev = dev_tab(tables::kTanhD);
static __device__ const DevTab<134 * 4> kTanhFDev = dev_tab(tables::kTanhF);
#endif
CPPWRF_MVT_ std::uint64_t tab_d(int k) {
#if defined(CPPWRF_DEVICE_CODE)
  return kTanhDDev.v[k];
#else
  return tables::kTanhD[k];
#endif
}
CPPWRF_MVT_ std::uint64_t tab_f(int k) {
#if defined(CPPWRF_DEVICE_CODE)
  return kTanhFDev.v[k];
#else
  return tables::kTanhF[k];
#endif
}
CPPWRF_MVT_ double d(std::uint64_t b) {
#if defined(CPPWRF_DEVICE_CODE)
  return __longlong_as_double(static_cast<long long>(b));
#else
  double v;
  std::memcpy(&v, &b, sizeof v);
  return v;
#endif
}
CPPWRF_MVT_ std::uint64_t db(double v) {
#if defined(CPPWRF_DEVICE_CODE)
  return static_cast<std::uint64_t>(__double_as_longlong(v));
#else
  std::uint64_t b;
  std::memcpy(&b, &v, sizeof b);
  return b;
#endif
}
CPPWRF_MVT_ float f(std::uint32_t b) {
#if defined(CPPWRF_DEVICE_CODE)
  return __uint_as_float(b);
#else
  float v;
  std::memcpy(&v, &b, sizeof v);
  return v;
#endif
}
CPPWRF_MVT_ std::uint32_t fb(float v) {
#if defined(CPPWRF_DEVICE_CODE)
  return __float_as_uint(v);
#else
  std::uint32_t b;
  std::memcpy(&b, &v, sizeof b);
  return b;
#endif
}
}  // namespace detail

// one lane of _ZGVbN2v_tanh_sse4
CPPWRF_MVT_ double tanh(double x) {
  using namespace detail;
  const std::uint64_t bx = db(x);
  const std::int32_t hi = std::int32_t(std::uint32_t(bx >> 32) & 0x7ffe0000u);  // pshufd $0xdd; pand
  if (hi > std::int32_t(0x7fe00000)) return ::cppwrf::libm::tanh(x);            // pcmpgtd; the scalar tanh
  std::int32_t t = std::int32_t(std::uint32_t(hi) - 0x3fbe0000u);                // psubd
  t = t > std::int32_t(0x760000) ? std::int32_t(0x760000) : (t > 0 ? t : 0);     // pcmpgtd, pand / andnps / orps
  const int e = int(std::uint32_t(t) >> 10) / 0x80 * 12;                         // psrld $10: bytes, 0x80 per entry
  const double r = d(bx & 0x7fffffffffffffffull) + d(tab_d(e));                  // andps; addpd (shift)
  double p = d(tab_d(e + 11)) * r + d(tab_d(e + 10));                            // C10 r + C9
  p = p * r + d(tab_d(e + 9));
  p = p * r + d(tab_d(e + 8));
  p = p * r + d(tab_d(e + 7));
  p = p * r + d(tab_d(e + 6));
  p = p * r + d(tab_d(e + 5));
  p = p * r + d(tab_d(e + 4));
  p = p * r + d(tab_d(e + 3));
  p = p * r + d(tab_d(e + 2));                                                   // ... + C1
  const double y = r * p + d(tab_d(e + 1));                                      // r p + C0
  return d(db(y) | (bx & 0x8000000000000000ull));                                // orps (sign of x)
}

// one lane of _ZGVbN4v_tanhf_sse4
CPPWRF_MVT_ float tanhf(float x) {
  using namespace detail;
  const std::uint32_t bx = fb(x);
  const std::int32_t m = std::int32_t(bx & 0x7ff80000u);                         // pand
  if (m > std::int32_t(0x7f000000)) return ::cppwrf::libm::tanh(x);              // pcmpgtd; the scalar tanhf
  std::int32_t t = std::int32_t(std::uint32_t(m) - 0x3cf80000u);                 // psubd
  t = t > 0 ? t : 0;                                                             // pmaxsd 0
  t = t < std::int32_t(0x4280000) ? t : std::int32_t(0x4280000);                 // pminsd
  const int e = int(std::uint32_t(t) >> 14) / 32 * 4;                           // psrld $14: bytes, 32 per entry
  const double xd = double(f(bx & 0x7fffffffu));                                 // andps; cvtps2pd
  double p = d(tab_f(e + 3)) * xd + d(tab_f(e + 2));                             // C3 x + C2
  p = p * xd;
  p = p + d(tab_f(e + 1));                                                       // + C1
  const double y = xd * p + d(tab_f(e));                                         // x p + C0
  return f(fb(float(y)) | (bx & 0x80000000u));                                   // cvtpd2ps; orps (sign of x)
}
}  // namespace cppwrf::mvec_tanh

#undef CPPWRF_MVT_
