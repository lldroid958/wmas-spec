// tb/tb_cmfb_edges.sv
// =============================================================================
// Task 62 (M2 codec, C §3 / C §3.1 / M2-COD-1): cmfb_analysis / cmfb_synthesis
// latency, busy-gating, GAP-1 ties, saturation rails, impulse group delay,
// mid-frame reset abort and deterministic sweep.  Standalone, self-checking,
// deterministic, Icarus (-g2012) compatible (no `return` inside tasks).
//
// Checks:
//   1. Synchronous active-low rst_n clears o_valid/o_busy and the output bus;
//      while i_valid==0 both banks hold o_valid==0, o_busy==0 and preserve
//      the last output bus even while the input bus toggles.
//   2. Exact accept->o_valid latency 325 clk (analysis) / 343 clk (synthesis),
//      o_busy high for exactly 325 / 343 clocks, o_valid a 1-cycle pulse with
//      o_busy clearing concurrently; i_valid pulsed with a corrupted payload
//      while busy is ignored (output identical to the clean run).
//   3. Back-to-back streaming with i_valid held high: 6 frames each at exact
//      period 326 / 344 clk, every frame captured (CAP) for the Python model.
//   4. GAP-1 half-away-from-zero ties at s=0 after reset (h_q17[0][0] == -1):
//      x[0]=+2^16 -> out[0][0]==-1, x[0]=-2^16 -> out[0][0]==+1; sign-aligned
//      3-frame saturation stimuli hit both rails +16777215 / -16777216 on
//      both banks (48-bit / 52-bit accumulators never overflow).
//   5. Impulse [2^23,0..0] + 3 zero frames through analysis->synthesis:
//      reconstructed 96-sample output peaks exactly at sample index 47.
//   6. Mid-frame synchronous rst_n abort in ST_MAC and ST_WB after non-zero
//      history: immediate idle with zeroed output bus, then an impulse frame
//      matches the fresh-reset golden response (no history leakage).
//   7. CAP records for 48 analysis / 46 synthesis deterministic 24-sample
//      frames (directed corners + seed-62 pseudo-random 25-bit frames) are
//      cross-checked sample-by-sample against reference/wmas_ref/cmfb.py
//      CmfbFixed by tb/test_cmfb_edges.py.
//
// CAP protocol (parsed by the Python harness, chronological order):
//   CAP RST epoch=<n>                 shared synchronous reset (both banks)
//   CAP ANA epoch=<n> idx=<i> x=<600-bit hex> sb=<600-bit hex>
//   CAP SYN epoch=<n> idx=<i> sb=<600-bit hex> x=<600-bit hex>
// Flat packing (ASSUMPTION A1, rtl headers): sample s at [25*s +: 25];
// subband out[b][j] at [25*(6*b+j) +: 25] (band-major, model layout).
//
// Race-free: stimulus driven only at negedge, state sampled at posedge + 1 ns.
// u_ana.state / u_syn.state are read by hierarchical reference for observation
// only (same convention as tb/tb_plc_band0_edges.sv); RTL is not modified.
//
// # ASSUMPTION: 10 ns clock period, 1 ns post-edge sampling step, 5 ms
//   watchdog (schedule is ~330 us); latencies 325/343 and periods 326/344
//   mirror rtl/cmfb_analysis.sv / rtl/cmfb_synthesis.sv headers (not pinned
//   in params/*.yaml; no params are loaded).  Directed saturation/tie/impulse
//   vectors and seed-62 random frames were generated from CmfbFixed.
// =============================================================================
`default_nettype none
`timescale 1ns/1ps
module tb_cmfb_edges;

  localparam integer LAT_A = 325;   // accept edge -> o_valid edge (analysis)
  localparam integer LAT_S = 343;   // accept edge -> o_valid edge (synthesis)

  reg clk = 1'b0;
  reg rst_n = 1'b0;

  reg         a_valid = 1'b0;
  reg [599:0] a_x = 600'd0;
  wire        a_ov;
  wire        a_busy;
  wire [599:0] a_sb;

  reg         s_valid = 1'b0;
  reg [599:0] s_sb = 600'd0;
  wire        s_ov;
  wire        s_busy;
  wire [599:0] s_x;

  cmfb_analysis u_ana (
      .clk      (clk),
      .rst_n    (rst_n),
      .i_valid  (a_valid),
      .i_x_flat (a_x),
      .o_valid  (a_ov),
      .o_busy   (a_busy),
      .o_sb_flat(a_sb)
  );

  cmfb_synthesis u_syn (
      .clk      (clk),
      .rst_n    (rst_n),
      .i_valid  (s_valid),
      .i_sb_flat(s_sb),
      .o_valid  (s_ov),
      .o_busy   (s_busy),
      .o_x_flat (s_x)
  );

  always #5 clk = ~clk;

  // ---- Coverage counters (exact deterministic counts asserted at the end) --
  integer cov_ana_frames = 0;
  integer cov_syn_frames = 0;
  integer cov_ana_busy   = 0;
  integer cov_syn_busy   = 0;
  integer cov_ana_stream = 0;
  integer cov_syn_stream = 0;
  integer cov_tie_pos    = 0;
  integer cov_tie_neg    = 0;
  integer cov_sat_ana    = 0;
  integer cov_sat_syn    = 0;
  integer cov_impulse    = 0;
  integer cov_ana_abort  = 0;
  integer cov_syn_abort  = 0;
  integer cov_idle_hold  = 0;
  integer cov_ignore     = 0;
  integer cov_resets     = 0;

  integer epoch = 0;
  integer a_idx = 0;
  integer s_idx = 0;
  string phase_tag = "init";

  // ---- Golden fresh-reset responses captured during the cascade phase ------
  reg [599:0] imp_sb0 = 600'd0;   // analysis response to the impulse frame
  reg [599:0] imp_x0  = 600'd0;   // synthesis response to imp_sb0
  reg [599:0] clean_a_sb = 600'd0;
  reg [599:0] clean_s_x  = 600'd0;
  reg [599:0] casc_sb [0:3];
  reg [599:0] casc_x  [0:3];

  // ---- Directed stimulus (generated from CmfbFixed, see header) ------------
  // GAP-1 ties: x[0] = +/-2^16, all other samples zero.
  localparam [599:0] TIE_POS = 600'h0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000010000;
  localparam [599:0] TIE_NEG = 600'h000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000001ff0000;
  // Impulse frame: x[0] = 2^23.
  localparam [599:0] IMP_X = 600'h000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000800000;
  localparam [599:0] ZERO_F = 600'd0;
  // Corrupted payload pulsed while busy (all-ones 25-bit lanes = -1 each).
  localparam [599:0] CORRUPT = {600{1'b1}};

  // Analysis sign-aligned saturation, band 0 slot 0 of frame C hits the rail.
  localparam [599:0] ASP_A = 600'h7fffffc000006000003000001800000c000005fffffeffffff7fffffc0000060000030000017fffffbfffffdfffffeffffff7fffffc000006000003000001800000c000006000002000000;
  localparam [599:0] ASP_B = 600'h800000bfffffdfffffeffffff7fffffbfffffdfffffeffffff7fffff8000001fffffeffffff7fffffbfffffdfffffeffffff800000bfffffdfffffeffffff7fffffbfffffdfffffeffffff;
  localparam [599:0] ASP_C = 600'h000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000001000001;
  localparam [599:0] ASN_A = 600'h800000bfffffdfffffeffffff7fffffbfffffe000003000001800000bfffffdfffffeffffff800000c000006000003000001800000bfffffdfffffeffffff7fffffbfffffdfffffe000000;
  localparam [599:0] ASN_B = 600'h7fffffc000006000003000001800000c0000060000030000018000008000002000003000001800000c0000060000030000017fffffc000006000003000001800000c000006000003000001;
  localparam [599:0] ASN_C = 600'h000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000ffffff;
  // Synthesis sign-aligned saturation, output sample 0 of frame C hits the rail.
  localparam [599:0] SSP_A = 600'h7fffffc000005ffffff0000017fffff8000002000002ffffff800000bfffffe0000020000007fffffbfffffdfffffeffffff7fffff8000001fffffeffffff7fffffbfffffdfffffe000000;
  localparam [599:0] SSP_B = 600'h800000c000006000003000001800000c000005fffffeffffff7fffffbfffffdfffffeffffff800000bfffffe000002ffffff800000bfffffe000002ffffff800000bfffffe000002ffffff;
  localparam [599:0] SSP_C = 600'h00000000000000000000000000000003fffffc0000000000000000000000000000001000001000000000000000000000000000000000000000000000000000000000000000000001000001;
  localparam [599:0] SSN_A = 600'h800000bfffffe000002ffffff8000008000001ffffff0000017fffffc000005fffffe000000800000c0000060000030000018000008000002000003000001800000c000006000002000000;
  localparam [599:0] SSN_B = 600'h7fffffbfffffdfffffeffffff7fffffbfffffe000003000001800000c0000060000030000017fffffc000005ffffff0000017fffffc000005ffffff0000017fffffc000005ffffff000001;
  localparam [599:0] SSN_C = 600'h000000000000000000000000000000040000040000000000000000000000000000000ffffff000000000000000000000000000000000000000000000000000000000000000000000ffffff;

  // Seed-62 pseudo-random 25-bit frames (stdlib random.Random(62), see
  // tb/test_cmfb_edges.py; values uniform in [-2^24, 2^24-1]).
  localparam [599:0] A_PROBE = 600'h89e90c32a83f49c554350abb9ecdbebe90b6fcbdf1ff135e0071328f38f92a63df1877db42fd7e7f182b7dae0feb39a56704dfc885ebcca04d89fe23d507a6df3fb7cf4b26856f9bb12df6;
  localparam [599:0] A_STR0 = 600'h1abbe8bd2213d98fcf2760591b410eee37307bfe7689976e6d870201732caae3e6321b115f6e3f09c8795cc7e41d44b4fcb014b70b0eb17921fcf02da2daf39805d97b765c7391c0976a2a;
  localparam [599:0] A_STR1 = 600'h0dbfd6daad9894548a98801572fbc7415283afc749797718c368d90dc4189e2c84c5f492d7b39661b407c89dca94a09ad87a2f7959a346af5314b65921e632fc049e8e82d0f4e42dcf1add;
  localparam [599:0] A_STR2 = 600'h9153eee33f1b0d4141ef1bb3f511b3b97ca69139ce0b25fd2bd66677eb2055fe01428806af64e20b8820691dba2815436d494fd6d0ce5fa089aa5b8f10c97372b72a653e8ef7619809d9eb;
  localparam [599:0] A_STR3 = 600'h53f56d97076db330538f95116050861adc573f4ff36a03b33f1c879518d67613362f404bb1e78250f59a3df47fbec3b0231792d6968f1772be8f15620981da6bb5f8ec199b6133571e9b66;
  localparam [599:0] A_STR4 = 600'h889731eb54bb814e9a73be8b30c8e1cfb19a6cea91d174f23c2112e82f9f40f4badee6a1d78425730a84e0d321649e62590b58bb43e2b02015271211ce56d3e7c797c3c31a28146ad6a16f;
  localparam [599:0] A_STR5 = 600'h965318a08deb589f11673d756b3edde7d250df41d153744727d5c30402bf308db73858c103188a49993e64408626071cebfb591a8911810d91b8fa5098d68e77731fab5e64305ebeb15591;
  localparam [599:0] A_HIST0 = 600'hd9cc82581052cc891985158e4823c3db229538509414ea92f6fb84ca7174437f8e23050dc520dcb6416f6cf350aca45876f5bbd88da7f51c00ad366df770e1da6ff4dfe048cb7871b1cc4a;
  localparam [599:0] A_HIST1 = 600'h99a0c0f70ed1a4ca7b1947e8565587c632c5e09b9afa2eff4110506abf982f63dcfc6f890313ba8ab77b30bc1f9e91bc22c49f92b9f36edcf3852eb36c990e6cd3bbfce076b2d8e7fd6535;
  localparam [599:0] A_RND00 = 600'h164fcb3f771f452e4081a397419ba352642bda7d7c72a08b86857ddcc21efc7e55ebaf7f9c5ec84e57189c279c31ce751686265158aab0e2227d1cdc26c88471fa094795bdd088f9538554;
  localparam [599:0] A_RND01 = 600'ha4990ba6d3722168d02af3da17a7cce2de876ae3cab14aea40b1c37f0416330091100eb405110c96ef647b8baedb500ced4fe11c4b58da16491739c953aaddf18be77a4db6e5fb3b57f69e;
  localparam [599:0] A_RND02 = 600'h2d0d89d599786139e1f063cd6be2cf29a3f7a58ac8626858d1d163f7b5123114137342fcd58aa546bb5ae397e3a0ef7fc0ba419c7728ecb7cc42353c552d828b6c8d65b6392c6dfd2c9379;
  localparam [599:0] A_RND03 = 600'h7f54386a4eb392b21c9481a9a643f4ed04edb85c29d1798eb21f79459a48364d69b7007099226d64ed713e25196cbee49dd60657a4e8c3969a1c57e590fc89593451af49c70ea6754ccb53;
  localparam [599:0] A_RND04 = 600'h6b7a4bc7f7e5b4e905af7d1b0729d00df6265cac85c01fe745e2df949e78259fe825e835c590867afe7b07c80a2a5e92ea5ed9033135e9aed709df3e610348d75021a5673e51f4648d635a;
  localparam [599:0] A_RND05 = 600'h1668fdf7bc37abbd7840bb8860199c0b999d0c16943a19f131cd391566649bcdaf8d16b30cecc0f75da8fb8f1aa12bef0e11a3c08b9bbbf3ff7336f5872f61077e0d0387c9fb39e1e2e9f5;
  localparam [599:0] A_RND06 = 600'h5edb51c36febd788c4323ba96a551a6352cb1bfab6e422ad8641afd1fa113aaf3a7de9824880092dbc0faf5268667942773c15638647a60656798dbfc43fb2a9b29673499ec0c4ae121772;
  localparam [599:0] A_RND07 = 600'hca9ff8b2a250d59d4982eae6328dc22ec588ba0eb8c40caadb0c0586088abf5cc97b150200f6c44e6742cc6d2a0a3223df98942a575c155fa05c36872ef960ea3e59adf80c1f3679082fb7;
  localparam [599:0] A_RND08 = 600'hac6b8ceb63193b94775b54b7d20a920822f166ec8db7d13418fe2dee269a045519673f22e33ec55d461aba16e645d4b5c3b4eed7d56e5f51d96741b2d2d651d2877ee6b1e23f8eed045476;
  localparam [599:0] A_RND09 = 600'h2e6821809cffff75762c7f1bd613c261d891245d4dc9a7828c8cd846d2d2125c875c949b3fd879316eceed261b0931b844848c12d27bf7f3fe4408470374b128d4614d36f07d05bce7fbae;
  localparam [599:0] A_RND10 = 600'h2dcd986d9fcd13e53fd5102fd8f7755e27b2d9d0d3813d56e92e83f021c28f45a2a0a377816ed5c7e92d12ff83698a5c82959bdeacd6794dda3d3faa02d31dbaf9e797968b54cbcf5eac6e;
  localparam [599:0] A_RND11 = 600'hf85047d1ea64162c87058c3a8e6a4037866ed1f57afc04abdf41f9104d046cffb8d1dec0fb6ed59929c121e676779d0485fa3e25b227bfbdcec3b8f8ccf96518cbf60847e715d63bcb9301;
  localparam [599:0] A_RND12 = 600'hebb330e334d20eac5602560ca2a1e92e0f06e39f6987f984bc3d37f85d32a354f24223fe89e6cdb96c7c2915b1a32bb70921bceee516cbe56073e0b11a30379d304c5117c05b113ff13574;
  localparam [599:0] A_RND13 = 600'hd4301d7ee6ecfcdd2ec4dd1aa463eb9154aca9b9cee3d1cce13ac02fd64b61d9b6a2476838b11b85809003ef1b84233276e79909818602ad3214817400462acc8488fa6e63e8dc1fff5fe5;
  localparam [599:0] A_RND14 = 600'h418854de6aab3c4290561458ff600e6b6ca984374f47f249587da90bf41766004614622a3f3f5e31608f2be75e748e725feeb654bcf27da7ad7f95562b02231ec5051d4824a8c3bc1c1756;
  localparam [599:0] A_RND15 = 600'h455c6048a20bb2bee7b7a473262efa5b7a3a1571cad33cd2155bff53fec8bf656f159d1ffa8e738e3ee1f8ff77bfc7e770ca38484a7f1a4099cf1dad187b2012cee5be4fba61c552e714f5;
  localparam [599:0] A_RND16 = 600'h09f3513256b8331058ebf4c93b6439ca73d43474f87e056e118ddc1853f5ffe3eb75a17966eb7292a9ec49c83a4b40af12a11e99788a4f5b55b07ad63fd4472e86f6f18895e26f2a6e6717;
  localparam [599:0] A_RND17 = 600'h831f3fb5a661ec44355bcc5cb1196149ccf76c39131750722aef55fd938df756ee0cc2b74bff5c6f53ebb04839ec644023ab7a8ed1309afb1e59731e193ed36c472ee2827374ae00b2f04a;
  localparam [599:0] A_RND18 = 600'hf2adb39ff773f120bdc556fb69f2c0c4eb5418f612d613ae377d4c8ba2cf7e77d01cb6840c50ccd5951ee54b3854f248dedad1aff98d8d36bc1650c253def52165971e464c7b699a27d5e7;
  localparam [599:0] A_RND19 = 600'h042b6f76a8db7d40823178d85ded98b4aef132e73acb35f096707da40ba40d9ccf391f7c145c7d991e609f4f0f2ca2bf926bff78e792558df66839280ea0d261307bb43c2985f5d2768647;
  localparam [599:0] A_RND20 = 600'h69ed475d125b4594ed3b127237d46d30d362b5ac597f34a8bb4c05ea519e8a5bed76945313e3ed9e0257633387e2d9099c296a5dcf5dc9deaf4cefc25ea85605de17b3bd4f1f74b8cd7ecd;
  localparam [599:0] A_RND21 = 600'h39efc2a92dbdc4f26ca07a427902baa05bcd4b7b0284bccaeabe032933c2a2dbe5408ffdd9bd218cc1f9ffec129483dff20596da772506b44301c1263c7bdf01290ae821d94df0d3726544;
  localparam [599:0] A_RND22 = 600'h8b6b66619410f92f36df562d8024522d1063f80ed3eb192d5be28ec0d2a4609c4ad66b609ad8249b020431d30f5dcaeec3f7e1dcf4e64c58cac693c4ef7c9d0a15d0fe1f492b28400999d1;
  localparam [599:0] A_RND23 = 600'h153d6e72a942e32e648d04d68afa04000de9d868be39348d7e81076cfa269cf8078dabbcc76119bbec443ae69d0ea54360abc1bfa00a383eb4ca6fe0eaca2e0b29f16f6ddfe89d0a30bebc;
  localparam [599:0] S_PROBE = 600'hc2d3eb0792e16973517e1b891f2c0350808d948289cf13b740c787f14286810b4f25db1d7ea3d8ad0583c9d7486dc3e5230aeabb17a059a967b9c5e7b22d3f56f5c1c1c9111edd8d1aae88;
  localparam [599:0] S_STR0 = 600'hb10dc4726ef40bd4c519682e73e1e024a91da6269f62bfc6714416cc73f58ef2287b14acc9159d380be0e518a48dc28e86342bac712fd7f6e98e3733f82fe7176492169bdbdc7996cd88ca;
  localparam [599:0] S_STR1 = 600'hf0d6195a22d23dc46380357514dd82db425ed115ff61bcbc6c4c21782a107e4fb8ee9eae1988b0b04f0c4bfeab4da1a1aac0ffc83362519a25d756ace61ed08b1f897fb783eff250cf8390;
  localparam [599:0] S_STR2 = 600'hcbac5cc768f0b36235d721332935a4c8ae042cbbdcfeca5627cfb31660895625fafb54a2ddd18fbc81fcae39dd0bda21358b68aa83b9be623d8dc03335c3cd359a50ab77f14f795a552a1c;
  localparam [599:0] S_STR3 = 600'h0a79d7dc944f6f3b5e15f43b791b3a75eb1c386233ed828b574aa1de602d3d4b43067acff65fe7f41bba11f2fc7b2f1825f542f539be33260afd6700f33e91c33bdb0297ef8f46d2cd8ac2;
  localparam [599:0] S_STR4 = 600'h18c7d49ab17f640008832b2799177d2623957d0bc592287a5417151816f86d361c29a673d4cd4eef7feb6eb1c3a4d3e92fb6959cc0ad9ec3445dd9f17ded82ae0b080303c8c3da77839d4a;
  localparam [599:0] S_STR5 = 600'hd7280e59264953e13bd0430ee55396371d1eab36ce3b4e1fbfaf5764609cf1e777919cebfa4539fd03144f7dbf1624425816e2f9f6b3d450e735f7965fd3d2bd5a7b109e403991b6d497fd;
  localparam [599:0] S_RND00 = 600'h066fb3f1871fb0367281fd3735acd74f375d8ecba99b13b58c752519b0399185675d3b8be88859aefe7fdbb3872f629ce308ea5c89206b52f0e0dda4069810983cbde938de45bfd5ba7f70;
  localparam [599:0] S_RND01 = 600'ha57c0aa5f69995601720faef7835f5ac8898c875d4bd31c513ef0ae8ddab53239eaedfad3f1a6b4349465d21fec44ed4c70f79f3fbc4af16dd4ec50dc9f6238746563ce30c2da49a5e3b07;
  localparam [599:0] S_RND02 = 600'h270ce263af478f5961be29dc200d04fd7935060bbc91018cc208a2d70c908b4b0a2c99b41c8393255e6228b83965da859e19af51d2c4fa1b1c20ee51d4f22dd4d1a4b8bca7e80463480f85;
  localparam [599:0] S_RND03 = 600'h9047ad49047049841ee3d2fe5c27362a4144eab016e776b310320abe9ed1f5861c078cacbd81997e744cc94bac30ff21b61260e509641c4716986b8b61dd64e1d3a31b1fdebb43e93b6992;
  localparam [599:0] S_RND04 = 600'hb47ec84d89aa4bf5c4636034b5e5382596c71a0dc7e7ff9ce983678c71f604ed16e2f2ef4c6eee4e42061ce70a20f9a09dffba614c1e0844ee6a676cf29ef33a1c51e659acc4fca7434c6c;
  localparam [599:0] S_RND05 = 600'hedfa37b64f4fc42602dc2558968e9c8f8aa87eaec1ab184b7599e821df77e205d32189604db003180a155d1242f046d11386407c961542b550be5b093c546d002ee145204283519b837ba4;
  localparam [599:0] S_RND06 = 600'hb205fc175430ae14dde5b008ee174344b75f5f284a554efdb78d598a7dbdc9d92cb1c6d29fb360799233cb6945d888c9a76fb07a71135ba7499abc7edc11e3862898f4e7d7008e35f91874;
  localparam [599:0] S_RND07 = 600'h229cd1c11bb04f959d6cdeff649f281caf037521103df363205fd0646d4b9be13d8bc9b35bb47af4fa688d885b9862b7d3ff5055eb8c1e040ac95d86681d61d0aa1099af73149187c741b8;
  localparam [599:0] S_RND08 = 600'h19851938a280da58d7069646f6579333764da9ff25baf1ed2040ec0eaeff6b5cf21d7eea571560b08b69fd89514623c75ab0c95c05af877ff3ac5a1d3695b6a29858dbc897f8f992f3479d;
  localparam [599:0] S_RND09 = 600'h452670333039e2a072b2f99e2c4cceea9ff1e01876527a0c86feedd2060cfdcecc3df975e7ed9e0648526961282645f56921167c0e2f0531ff768111a013d9e54e759cb8b693238dd864cc;
  localparam [599:0] S_RND10 = 600'h839a545ff58860ac0b6ec149634bba93dc62f6886919890d09a3e9e7ec59ec3bf1a4972b89b89958559e725a40345b5711cfaae3e43290717951de4f84e0b085c8bef517c46a817d6b5f06;
  localparam [599:0] S_RND11 = 600'hcdaa2e80d965e2fda811d2d2bf89e61759fbad200757eccbdeacf37840fe8dfef26a67cc5858d8d9b6cba4f872a4baf4eef1073fede39a269ae438df47a29e029840e2c18da8b6c414f30a;
  localparam [599:0] S_RND12 = 600'hf57a0fde1f22e11f38f4819ac20e3c3eb7412cea51e5950ce3b064fa676b55ddc26d705f476af083e68d9773cb22e238f616314876d973988e32c52216fce50839cd537f0a426f55c6661a;
  localparam [599:0] S_RND13 = 600'h8614c270cf6b161e3ac078ee166ecd0fca68949ca0bdf7e0461a9f79ff7cecf9af1a3270d8f061e33044f2ad02ea9c6aa9f71f337f70c7b899dbfaadc1aaab7fad5642c9c5717114eaa529;
  localparam [599:0] S_RND14 = 600'h0434837a1ddf416a7bd463586e0e95f218cb5bac99f820b2bc33504c0a9afc54bc45e6008c09e16501ba47ff240a66028c80a6ab5fd956838aca666fae21386a9b2a7a449fa89a799213d1;
  localparam [599:0] S_RND15 = 600'he908f77080693f7cff3df6cd11f81fc9e54c42fbd3d87003aaab794787e9fbffa09460172d5726e36ea0249c3663c04b894de81693770b74e11ef4ba1b49162e8828967a61bb9f02098fd0;
  localparam [599:0] S_RND16 = 600'h9ed2b8f6804c08b5127a44a07429e910b3d2834ae553f92688165c72977428759f9b9e4c04c9a0b252cedf27f9225a17449e44aeb084b50990c0d9dc753d65f3c5d4573c076cad631f00ff;
  localparam [599:0] S_RND17 = 600'h8dc9fd12b3af4786412fb58dc11f0ce0f0d3f8d3da2b4beb88df0b5a4115b64eae4c324f7da3f0bea848e2bf427ae83acd867834d49eeaded3a4f419439247687591572c5c6d1b3fb671fd;
  localparam [599:0] S_RND18 = 600'h458516820e36d72870f709b65e3a61cc25999483d44cac1b0cbad5b0cfe7ac3a1386268c01f913732f5eeae1fed1ae97ccacddba50f7498c953fa776a80595a30c0167d65d8f1ce30a0ca5;
  localparam [599:0] S_RND19 = 600'hf5abdf4a67cb87ef48562b1088f0c4c4956cedf9feeac704ffc5d49735d82ed1b998dffa6bdc02d9fa6c8c36d63c8567078387858f3df398763a281e28e05c30d9607a8df41a63f703192a;
  localparam [599:0] S_RND20 = 600'h598f348ac3ba5fce4e1abf93e962044d7fa695f8c8711f94f6f2b76ca9d53524ebb2310bff6a40c0a49fb6b37d5a99876efed7c6027a4e7a396f7f652d9d3cbaf953c4420f062da763f057;
  localparam [599:0] S_RND21 = 600'h3ff8d7d3049b7bd0d5924f664d338d53473090e96303093d21d7f95bc5ae8dccfc98d3b70809c0d1c39cd8a1e7e3d3263b6110757dc6e55269c8b290df19268966228e609864b08827c30e;
  localparam [599:0] S_RND22 = 600'h30b84c58689e7eb3c6c985fe143a176a13bce91d365ee01a44552f1a4600c0c28eb20c435c5c4673c2a900f577138d284895fb64f40033b057592700c7fcf18dd93b9c2143c8dcefafadb8;
  localparam [599:0] S_RND23 = 600'h1146a18ca0add2afb5dc1378e191a80499b87aa39e1868735a640181a968930e00e166696ac9f1aebc12234577128c59b8190f21a8ff5adaef4b74690c55a445bbe891165b4284449cc42e;

  // ---- Helpers --------------------------------------------------------------
  task automatic check(input bit cond, input string msg);
    begin
      if (cond !== 1'b1)
        $fatal(1, "FAIL at %0t [%s]: %s", $time, phase_tag, msg);
    end
  endtask

  function automatic signed [24:0] get25(input [599:0] f, input integer i);
    reg [24:0] raw;
    begin
      raw = f[25*i +: 25];
      get25 = raw;
    end
  endfunction

  function automatic integer abs25(input signed [24:0] v);
    begin
      abs25 = (v < 0) ? -v : v;
    end
  endfunction

  task automatic cap_ana(input [599:0] x, input [599:0] sb);
    begin
      $display("CAP ANA epoch=%0d idx=%0d x=%h sb=%h", epoch, a_idx, x, sb);
      a_idx = a_idx + 1;
      cov_ana_frames = cov_ana_frames + 1;
    end
  endtask

  task automatic cap_syn(input [599:0] sb, input [599:0] x);
    begin
      $display("CAP SYN epoch=%0d idx=%0d sb=%h x=%h", epoch, s_idx, sb, x);
      s_idx = s_idx + 1;
      cov_syn_frames = cov_syn_frames + 1;
    end
  endtask

  // Watchdog: generous margin over the ~330 us deterministic schedule.
  // # ASSUMPTION: 5 ms sim-time watchdog, TB choice not a repo parameter.
  initial begin
    #5000000;
    $fatal(1, "FAIL: watchdog timeout, stimulus did not complete");
  end

  // Continuous protocol monitor (read-only): o_valid never overlaps o_busy.
  initial begin
    forever begin
      @(posedge clk); #1;
      if (rst_n === 1'b1) begin
        if ((a_ov === 1'b1) && (a_busy === 1'b1))
          $fatal(1, "FAIL at %0t: analysis o_valid while busy", $time);
        if ((s_ov === 1'b1) && (s_busy === 1'b1))
          $fatal(1, "FAIL at %0t: synthesis o_valid while busy", $time);
      end
    end
  end

  // ---- Reset ----------------------------------------------------------------
  // Synchronous active-low reset, checked on both banks; emits CAP RST.
  task automatic reset_pulse;
    begin
      @(negedge clk);
      rst_n = 1'b0;
      a_valid = 1'b0;
      s_valid = 1'b0;
      repeat (2) begin
        @(posedge clk); #1;
        check(a_ov === 1'b0, "reset: analysis o_valid == 0");
        check(a_busy === 1'b0, "reset: analysis o_busy == 0");
        check(a_sb === 600'd0, "reset: analysis o_sb_flat == 0");
        check(s_ov === 1'b0, "reset: synthesis o_valid == 0");
        check(s_busy === 1'b0, "reset: synthesis o_busy == 0");
        check(s_x === 600'd0, "reset: synthesis o_x_flat == 0");
      end
      @(negedge clk);
      rst_n = 1'b1;
      epoch = epoch + 1;
      a_idx = 0;
      s_idx = 0;
      cov_resets = cov_resets + 1;
      $display("CAP RST epoch=%0d", epoch);
      @(posedge clk); #1;
      check(a_busy === 1'b0, "reset: analysis idle after release");
      check(s_busy === 1'b0, "reset: synthesis idle after release");
    end
  endtask

  // ---- Single-frame tasks ----------------------------------------------------
  // One accepted frame with full timing/handshake checks.  If corrupt, pulse
  // i_valid with CORRUPT payload on busy edges 100..102 (must be ignored).
  // Ends one idle edge after the o_valid pulse.
  task automatic ana_single(input [599:0] x, input bit corrupt,
                            output [599:0] sb);
    integer k;
    begin
      @(negedge clk);
      a_valid = 1'b1;
      a_x = x;
      @(posedge clk); #1;                 // accept edge
      check(a_busy === 1'b1, "ana: o_busy high at accept");
      check(a_ov === 1'b0, "ana: no o_valid at accept");
      cov_ana_busy = cov_ana_busy + 1;
      @(negedge clk);
      a_valid = 1'b0;
      for (k = 1; k <= LAT_A - 1; k = k + 1) begin
        @(posedge clk); #1;
        check(a_busy === 1'b1, "ana: o_busy high during 325-cycle run");
        check(a_ov === 1'b0, "ana: o_valid only at cycle 325");
        cov_ana_busy = cov_ana_busy + 1;
        if (corrupt && (k == 99)) begin
          @(negedge clk);
          a_valid = 1'b1;
          a_x = CORRUPT;
        end
        if (corrupt && (k == 102)) begin
          @(negedge clk);
          a_valid = 1'b0;
          a_x = x;
        end
      end
      @(posedge clk); #1;                 // LAT_A-th edge after accept
      check(a_ov === 1'b1, "ana: o_valid pulse at 325 clk");
      check(a_busy === 1'b0, "ana: o_busy low with o_valid");
      sb = a_sb;
      @(posedge clk); #1;                 // pulse-width / idle edge
      check(a_ov === 1'b0, "ana: o_valid is a 1-cycle pulse");
      check(a_busy === 1'b0, "ana: idle after frame");
    end
  endtask

  task automatic syn_single(input [599:0] sb_in, input bit corrupt,
                            output [599:0] x_out);
    integer k;
    begin
      @(negedge clk);
      s_valid = 1'b1;
      s_sb = sb_in;
      @(posedge clk); #1;                 // accept edge
      check(s_busy === 1'b1, "syn: o_busy high at accept");
      check(s_ov === 1'b0, "syn: no o_valid at accept");
      cov_syn_busy = cov_syn_busy + 1;
      @(negedge clk);
      s_valid = 1'b0;
      for (k = 1; k <= LAT_S - 1; k = k + 1) begin
        @(posedge clk); #1;
        check(s_busy === 1'b1, "syn: o_busy high during 343-cycle run");
        check(s_ov === 1'b0, "syn: o_valid only at cycle 343");
        cov_syn_busy = cov_syn_busy + 1;
        if (corrupt && (k == 99)) begin
          @(negedge clk);
          s_valid = 1'b1;
          s_sb = CORRUPT;
        end
        if (corrupt && (k == 102)) begin
          @(negedge clk);
          s_valid = 1'b0;
          s_sb = sb_in;
        end
      end
      @(posedge clk); #1;                 // LAT_S-th edge after accept
      check(s_ov === 1'b1, "syn: o_valid pulse at 343 clk");
      check(s_busy === 1'b0, "syn: o_busy low with o_valid");
      x_out = s_x;
      @(posedge clk); #1;                 // pulse-width / idle edge
      check(s_ov === 1'b0, "syn: o_valid is a 1-cycle pulse");
      check(s_busy === 1'b0, "syn: idle after frame");
    end
  endtask

  // ---- Idle-hold task ---------------------------------------------------------
  // With i_valid == 0, toggle the input bus; outputs must hold exactly.
  task automatic ana_idle_hold(input [599:0] held);
    integer k;
    begin
      for (k = 0; k < 8; k = k + 1) begin
        @(negedge clk);
        a_x = (k % 2 == 0) ? CORRUPT : ~held;
        @(posedge clk); #1;
        check(a_ov === 1'b0, "ana idle: o_valid == 0");
        check(a_busy === 1'b0, "ana idle: o_busy == 0");
        check(a_sb === held, "ana idle: o_sb_flat held");
      end
      cov_idle_hold = cov_idle_hold + 1;
    end
  endtask

  task automatic syn_idle_hold(input [599:0] held);
    integer k;
    begin
      for (k = 0; k < 8; k = k + 1) begin
        @(negedge clk);
        s_sb = (k % 2 == 0) ? CORRUPT : ~held;
        @(posedge clk); #1;
        check(s_ov === 1'b0, "syn idle: o_valid == 0");
        check(s_busy === 1'b0, "syn idle: o_busy == 0");
        check(s_x === held, "syn idle: o_x_flat held");
      end
      cov_idle_hold = cov_idle_hold + 1;
    end
  endtask

  // ---- Streaming tasks ---------------------------------------------------------
  // 6 frames with i_valid held continuously high; accept-to-accept period is
  // exactly LAT+1 (326 / 344).  CAP emitted for every frame.
  task automatic ana_stream(input [599:0] f0, input [599:0] f1,
                            input [599:0] f2, input [599:0] f3,
                            input [599:0] f4, input [599:0] f5);
    reg [599:0] fr [0:5];
    reg [599:0] sb;
    integer f, k;
    begin
      fr[0] = f0; fr[1] = f1; fr[2] = f2;
      fr[3] = f3; fr[4] = f4; fr[5] = f5;
      @(negedge clk);
      a_valid = 1'b1;
      a_x = fr[0];
      for (f = 0; f < 6; f = f + 1) begin
        @(posedge clk); #1;               // accept edge for frame f
        check(a_busy === 1'b1, "ana stream: o_busy high at accept");
        check(a_ov === 1'b0, "ana stream: no o_valid at accept");
        cov_ana_busy = cov_ana_busy + 1;
        @(negedge clk);
        if (f == 5) a_valid = 1'b0;
        else a_x = fr[f+1];
        for (k = 1; k <= LAT_A - 1; k = k + 1) begin
          @(posedge clk); #1;
          check(a_busy === 1'b1, "ana stream: o_busy high mid-frame");
          check(a_ov === 1'b0, "ana stream: o_valid only at period end");
          cov_ana_busy = cov_ana_busy + 1;
        end
        @(posedge clk); #1;               // o_valid edge (accept + LAT_A)
        check(a_ov === 1'b1, "ana stream: o_valid at exact period");
        check(a_busy === 1'b0, "ana stream: o_busy clears with o_valid");
        sb = a_sb;
        cap_ana(fr[f], sb);
        cov_ana_stream = cov_ana_stream + 1;
      end
      @(posedge clk); #1;                 // idle edge after last frame
      check(a_ov === 1'b0, "ana stream: o_valid is a 1-cycle pulse");
      check(a_busy === 1'b0, "ana stream: idle after last frame");
    end
  endtask

  task automatic syn_stream(input [599:0] f0, input [599:0] f1,
                            input [599:0] f2, input [599:0] f3,
                            input [599:0] f4, input [599:0] f5);
    reg [599:0] fr [0:5];
    reg [599:0] x_out;
    integer f, k;
    begin
      fr[0] = f0; fr[1] = f1; fr[2] = f2;
      fr[3] = f3; fr[4] = f4; fr[5] = f5;
      @(negedge clk);
      s_valid = 1'b1;
      s_sb = fr[0];
      for (f = 0; f < 6; f = f + 1) begin
        @(posedge clk); #1;               // accept edge for frame f
        check(s_busy === 1'b1, "syn stream: o_busy high at accept");
        check(s_ov === 1'b0, "syn stream: no o_valid at accept");
        cov_syn_busy = cov_syn_busy + 1;
        @(negedge clk);
        if (f == 5) s_valid = 1'b0;
        else s_sb = fr[f+1];
        for (k = 1; k <= LAT_S - 1; k = k + 1) begin
          @(posedge clk); #1;
          check(s_busy === 1'b1, "syn stream: o_busy high mid-frame");
          check(s_ov === 1'b0, "syn stream: o_valid only at period end");
          cov_syn_busy = cov_syn_busy + 1;
        end
        @(posedge clk); #1;               // o_valid edge (accept + LAT_S)
        check(s_ov === 1'b1, "syn stream: o_valid at exact period");
        check(s_busy === 1'b0, "syn stream: o_busy clears with o_valid");
        x_out = s_x;
        cap_syn(fr[f], x_out);
        cov_syn_stream = cov_syn_stream + 1;
      end
      @(posedge clk); #1;                 // idle edge after last frame
      check(s_ov === 1'b0, "syn stream: o_valid is a 1-cycle pulse");
      check(s_busy === 1'b0, "syn stream: idle after last frame");
    end
  endtask

  // ---- Mid-frame abort tasks ---------------------------------------------------
  // Launch a frame, wait until the target state (ST_MAC=2 / ST_WB=4), then
  // assert synchronous rst_n (reset must win over i_valid).  Checks immediate
  // idle + zeroed output bus.  History must already be loaded by the caller.
  task automatic ana_abort(input [2:0] target_state);
    integer guard;
    begin
      @(negedge clk);
      a_valid = 1'b1;
      a_x = A_HIST1;
      @(posedge clk); #1;                 // accept edge
      check(a_busy === 1'b1, "ana abort: busy after accept");
      cov_ana_busy = cov_ana_busy + 1;
      @(negedge clk);
      a_valid = 1'b0;
      guard = 0;
      while ((u_ana.state !== target_state) && (guard < LAT_A)) begin
        @(posedge clk); #1;
        check(a_busy === 1'b1, "ana abort: still running before reset");
        cov_ana_busy = cov_ana_busy + 1;
        guard = guard + 1;
      end
      check(u_ana.state === target_state, "ana abort: reached target state");
      @(negedge clk);
      rst_n = 1'b0;
      a_valid = 1'b1;                     // reset must win over i_valid
      a_x = CORRUPT;
      @(posedge clk); #1;
      check(a_ov === 1'b0, "ana abort: o_valid cleared");
      check(a_busy === 1'b0, "ana abort: o_busy cleared");
      check(a_sb === 600'd0, "ana abort: o_sb_flat zeroed");
      @(negedge clk);
      rst_n = 1'b1;
      a_valid = 1'b0;
      epoch = epoch + 1;
      a_idx = 0;
      s_idx = 0;
      cov_resets = cov_resets + 1;
      $display("CAP RST epoch=%0d", epoch);
      repeat (2) begin
        @(posedge clk); #1;
        check(a_ov === 1'b0, "ana abort: no spurious valid after release");
        check(a_busy === 1'b0, "ana abort: idle after release");
      end
      cov_ana_abort = cov_ana_abort + 1;
    end
  endtask

  task automatic syn_abort(input [2:0] target_state);
    integer guard;
    begin
      @(negedge clk);
      s_valid = 1'b1;
      s_sb = S_PROBE;
      @(posedge clk); #1;                 // accept edge
      check(s_busy === 1'b1, "syn abort: busy after accept");
      cov_syn_busy = cov_syn_busy + 1;
      @(negedge clk);
      s_valid = 1'b0;
      guard = 0;
      while ((u_syn.state !== target_state) && (guard < LAT_S)) begin
        @(posedge clk); #1;
        check(s_busy === 1'b1, "syn abort: still running before reset");
        cov_syn_busy = cov_syn_busy + 1;
        guard = guard + 1;
      end
      check(u_syn.state === target_state, "syn abort: reached target state");
      @(negedge clk);
      rst_n = 1'b0;
      s_valid = 1'b1;                     // reset must win over i_valid
      s_sb = CORRUPT;
      @(posedge clk); #1;
      check(s_ov === 1'b0, "syn abort: o_valid cleared");
      check(s_busy === 1'b0, "syn abort: o_busy cleared");
      check(s_x === 600'd0, "syn abort: o_x_flat zeroed");
      @(negedge clk);
      rst_n = 1'b1;
      s_valid = 1'b0;
      epoch = epoch + 1;
      a_idx = 0;
      s_idx = 0;
      cov_resets = cov_resets + 1;
      $display("CAP RST epoch=%0d", epoch);
      repeat (2) begin
        @(posedge clk); #1;
        check(s_ov === 1'b0, "syn abort: no spurious valid after release");
        check(s_busy === 1'b0, "syn abort: idle after release");
      end
      cov_syn_abort = cov_syn_abort + 1;
    end
  endtask

  // ---- Stimulus schedule -------------------------------------------------------
  reg [599:0] tmp_sb;
  reg [599:0] tmp_x;
  integer i, j, peak_idx, peak_val, mag;

  initial begin
    // ---- Phase 0: power-on synchronous reset (requirement 1) ----------------
    phase_tag = "reset";
    repeat (3) begin
      @(posedge clk); #1;
      check(a_ov === 1'b0, "reset: analysis o_valid == 0");
      check(a_busy === 1'b0, "reset: analysis o_busy == 0");
      check(a_sb === 600'd0, "reset: analysis o_sb_flat == 0");
      check(s_ov === 1'b0, "reset: synthesis o_valid == 0");
      check(s_busy === 1'b0, "reset: synthesis o_busy == 0");
      check(s_x === 600'd0, "reset: synthesis o_x_flat == 0");
    end
    @(negedge clk);
    rst_n = 1'b1;
    epoch = 1;
    cov_resets = cov_resets + 1;
    $display("CAP RST epoch=%0d", epoch);
    @(posedge clk); #1;

    // ---- Phase 1: analysis latency / busy / ignore-while-busy (req 2) -------
    phase_tag = "ana_single";
    ana_single(A_PROBE, 1'b0, clean_a_sb);
    cap_ana(A_PROBE, clean_a_sb);
    ana_idle_hold(clean_a_sb);            // requirement 1 idle hold
    reset_pulse;
    ana_single(A_PROBE, 1'b1, tmp_sb);    // corrupted pulse while busy
    check(tmp_sb === clean_a_sb, "ana: busy-ignore output unaffected");
    cap_ana(A_PROBE, tmp_sb);
    cov_ignore = cov_ignore + 1;

    // ---- Phase 2: synthesis latency / busy / ignore-while-busy (req 2) ------
    phase_tag = "syn_single";
    reset_pulse;
    syn_single(S_PROBE, 1'b0, clean_s_x);
    cap_syn(S_PROBE, clean_s_x);
    syn_idle_hold(clean_s_x);             // requirement 1 idle hold
    reset_pulse;
    syn_single(S_PROBE, 1'b1, tmp_x);     // corrupted pulse while busy
    check(tmp_x === clean_s_x, "syn: busy-ignore output unaffected");
    cap_syn(S_PROBE, tmp_x);
    cov_ignore = cov_ignore + 1;

    // ---- Phase 3: GAP-1 directed ties (requirement 4) -----------------------
    phase_tag = "ties";
    reset_pulse;
    ana_single(TIE_POS, 1'b0, tmp_sb);
    check(get25(tmp_sb, 0) === -25'sd1, "tie+: out[0][0] == -1");
    cap_ana(TIE_POS, tmp_sb);
    cov_tie_pos = cov_tie_pos + 1;
    reset_pulse;
    ana_single(TIE_NEG, 1'b0, tmp_sb);
    check(get25(tmp_sb, 0) === 25'sd1, "tie-: out[0][0] == +1");
    cap_ana(TIE_NEG, tmp_sb);
    cov_tie_neg = cov_tie_neg + 1;

    // ---- Phase 4: saturation rails, both banks (requirement 4) --------------
    phase_tag = "sat_ana";
    reset_pulse;
    ana_single(ASP_A, 1'b0, tmp_sb); cap_ana(ASP_A, tmp_sb);
    ana_single(ASP_B, 1'b0, tmp_sb); cap_ana(ASP_B, tmp_sb);
    ana_single(ASP_C, 1'b0, tmp_sb); cap_ana(ASP_C, tmp_sb);
    check(get25(tmp_sb, 0) === 25'sh0FFFFFF, "ana sat+: +16777215 rail");
    cov_sat_ana = cov_sat_ana + 1;
    reset_pulse;
    ana_single(ASN_A, 1'b0, tmp_sb); cap_ana(ASN_A, tmp_sb);
    ana_single(ASN_B, 1'b0, tmp_sb); cap_ana(ASN_B, tmp_sb);
    ana_single(ASN_C, 1'b0, tmp_sb); cap_ana(ASN_C, tmp_sb);
    check(get25(tmp_sb, 0) === 25'sh1000000, "ana sat-: -16777216 rail");
    cov_sat_ana = cov_sat_ana + 1;

    phase_tag = "sat_syn";
    reset_pulse;
    syn_single(SSP_A, 1'b0, tmp_x); cap_syn(SSP_A, tmp_x);
    syn_single(SSP_B, 1'b0, tmp_x); cap_syn(SSP_B, tmp_x);
    syn_single(SSP_C, 1'b0, tmp_x); cap_syn(SSP_C, tmp_x);
    check(get25(tmp_x, 0) === 25'sh0FFFFFF, "syn sat+: +16777215 rail");
    cov_sat_syn = cov_sat_syn + 1;
    reset_pulse;
    syn_single(SSN_A, 1'b0, tmp_x); cap_syn(SSN_A, tmp_x);
    syn_single(SSN_B, 1'b0, tmp_x); cap_syn(SSN_B, tmp_x);
    syn_single(SSN_C, 1'b0, tmp_x); cap_syn(SSN_C, tmp_x);
    check(get25(tmp_x, 0) === 25'sh1000000, "syn sat-: -16777216 rail");
    cov_sat_syn = cov_sat_syn + 1;

    // ---- Phase 5: impulse group delay cascade (requirement 5) ---------------
    phase_tag = "impulse";
    reset_pulse;
    ana_single(IMP_X, 1'b0, casc_sb[0]); cap_ana(IMP_X, casc_sb[0]);
    imp_sb0 = casc_sb[0];
    for (i = 1; i < 4; i = i + 1) begin
      ana_single(ZERO_F, 1'b0, casc_sb[i]); cap_ana(ZERO_F, casc_sb[i]);
    end
    for (i = 0; i < 4; i = i + 1) begin
      syn_single(casc_sb[i], 1'b0, casc_x[i]); cap_syn(casc_sb[i], casc_x[i]);
    end
    imp_x0 = casc_x[0];
    peak_idx = -1;
    peak_val = -1;
    for (i = 0; i < 4; i = i + 1) begin
      for (j = 0; j < 24; j = j + 1) begin
        mag = abs25(get25(casc_x[i], j));
        if (mag > peak_val) begin
          peak_val = mag;
          peak_idx = 24*i + j;
        end
      end
    end
    check(peak_idx == 47, "impulse: reconstructed peak at sample 47");
    check(peak_val == 8388667, "impulse: peak magnitude matches model");
    cov_impulse = cov_impulse + 1;

    // ---- Phase 6: back-to-back streaming (requirement 3) --------------------
    phase_tag = "ana_stream";
    reset_pulse;
    ana_stream(A_STR0, A_STR1, A_STR2, A_STR3, A_STR4, A_STR5);
    phase_tag = "syn_stream";
    reset_pulse;
    syn_stream(S_STR0, S_STR1, S_STR2, S_STR3, S_STR4, S_STR5);

    // ---- Phase 7: mid-frame abort + history clear (requirement 6) -----------
    phase_tag = "ana_abort";
    reset_pulse;
    ana_single(A_HIST0, 1'b0, tmp_sb); cap_ana(A_HIST0, tmp_sb);
    ana_abort(3'd2);                      // ST_MAC
    ana_single(IMP_X, 1'b0, tmp_sb);
    check(tmp_sb === imp_sb0, "ana abort MAC: no history leakage");
    cap_ana(IMP_X, tmp_sb);
    reset_pulse;
    ana_single(A_HIST0, 1'b0, tmp_sb); cap_ana(A_HIST0, tmp_sb);
    ana_abort(3'd4);                      // ST_WB
    ana_single(IMP_X, 1'b0, tmp_sb);
    check(tmp_sb === imp_sb0, "ana abort WB: no history leakage");
    cap_ana(IMP_X, tmp_sb);

    phase_tag = "syn_abort";
    reset_pulse;
    syn_single(imp_sb0, 1'b0, tmp_x); cap_syn(imp_sb0, tmp_x);
    syn_abort(3'd2);                      // ST_MAC
    syn_single(imp_sb0, 1'b0, tmp_x);
    check(tmp_x === imp_x0, "syn abort MAC: no history leakage");
    cap_syn(imp_sb0, tmp_x);
    reset_pulse;
    syn_single(imp_sb0, 1'b0, tmp_x); cap_syn(imp_sb0, tmp_x);
    syn_abort(3'd4);                      // ST_WB
    syn_single(imp_sb0, 1'b0, tmp_x);
    check(tmp_x === imp_x0, "syn abort WB: no history leakage");
    cap_syn(imp_sb0, tmp_x);

    // ---- Phase 8: deterministic sweep (requirement 7) -----------------------
    phase_tag = "ana_sweep";
    reset_pulse;
    ana_single(A_RND00, 1'b0, tmp_sb); cap_ana(A_RND00, tmp_sb);
    ana_single(A_RND01, 1'b0, tmp_sb); cap_ana(A_RND01, tmp_sb);
    ana_single(A_RND02, 1'b0, tmp_sb); cap_ana(A_RND02, tmp_sb);
    ana_single(A_RND03, 1'b0, tmp_sb); cap_ana(A_RND03, tmp_sb);
    ana_single(A_RND04, 1'b0, tmp_sb); cap_ana(A_RND04, tmp_sb);
    ana_single(A_RND05, 1'b0, tmp_sb); cap_ana(A_RND05, tmp_sb);
    ana_single(A_RND06, 1'b0, tmp_sb); cap_ana(A_RND06, tmp_sb);
    ana_single(A_RND07, 1'b0, tmp_sb); cap_ana(A_RND07, tmp_sb);
    ana_single(A_RND08, 1'b0, tmp_sb); cap_ana(A_RND08, tmp_sb);
    ana_single(A_RND09, 1'b0, tmp_sb); cap_ana(A_RND09, tmp_sb);
    ana_single(A_RND10, 1'b0, tmp_sb); cap_ana(A_RND10, tmp_sb);
    ana_single(A_RND11, 1'b0, tmp_sb); cap_ana(A_RND11, tmp_sb);
    ana_single(A_RND12, 1'b0, tmp_sb); cap_ana(A_RND12, tmp_sb);
    ana_single(A_RND13, 1'b0, tmp_sb); cap_ana(A_RND13, tmp_sb);
    ana_single(A_RND14, 1'b0, tmp_sb); cap_ana(A_RND14, tmp_sb);
    ana_single(A_RND15, 1'b0, tmp_sb); cap_ana(A_RND15, tmp_sb);
    ana_single(A_RND16, 1'b0, tmp_sb); cap_ana(A_RND16, tmp_sb);
    ana_single(A_RND17, 1'b0, tmp_sb); cap_ana(A_RND17, tmp_sb);
    ana_single(A_RND18, 1'b0, tmp_sb); cap_ana(A_RND18, tmp_sb);
    ana_single(A_RND19, 1'b0, tmp_sb); cap_ana(A_RND19, tmp_sb);
    ana_single(A_RND20, 1'b0, tmp_sb); cap_ana(A_RND20, tmp_sb);
    ana_single(A_RND21, 1'b0, tmp_sb); cap_ana(A_RND21, tmp_sb);
    ana_single(A_RND22, 1'b0, tmp_sb); cap_ana(A_RND22, tmp_sb);
    ana_single(A_RND23, 1'b0, tmp_sb); cap_ana(A_RND23, tmp_sb);

    phase_tag = "syn_sweep";
    reset_pulse;
    syn_single(S_RND00, 1'b0, tmp_x); cap_syn(S_RND00, tmp_x);
    syn_single(S_RND01, 1'b0, tmp_x); cap_syn(S_RND01, tmp_x);
    syn_single(S_RND02, 1'b0, tmp_x); cap_syn(S_RND02, tmp_x);
    syn_single(S_RND03, 1'b0, tmp_x); cap_syn(S_RND03, tmp_x);
    syn_single(S_RND04, 1'b0, tmp_x); cap_syn(S_RND04, tmp_x);
    syn_single(S_RND05, 1'b0, tmp_x); cap_syn(S_RND05, tmp_x);
    syn_single(S_RND06, 1'b0, tmp_x); cap_syn(S_RND06, tmp_x);
    syn_single(S_RND07, 1'b0, tmp_x); cap_syn(S_RND07, tmp_x);
    syn_single(S_RND08, 1'b0, tmp_x); cap_syn(S_RND08, tmp_x);
    syn_single(S_RND09, 1'b0, tmp_x); cap_syn(S_RND09, tmp_x);
    syn_single(S_RND10, 1'b0, tmp_x); cap_syn(S_RND10, tmp_x);
    syn_single(S_RND11, 1'b0, tmp_x); cap_syn(S_RND11, tmp_x);
    syn_single(S_RND12, 1'b0, tmp_x); cap_syn(S_RND12, tmp_x);
    syn_single(S_RND13, 1'b0, tmp_x); cap_syn(S_RND13, tmp_x);
    syn_single(S_RND14, 1'b0, tmp_x); cap_syn(S_RND14, tmp_x);
    syn_single(S_RND15, 1'b0, tmp_x); cap_syn(S_RND15, tmp_x);
    syn_single(S_RND16, 1'b0, tmp_x); cap_syn(S_RND16, tmp_x);
    syn_single(S_RND17, 1'b0, tmp_x); cap_syn(S_RND17, tmp_x);
    syn_single(S_RND18, 1'b0, tmp_x); cap_syn(S_RND18, tmp_x);
    syn_single(S_RND19, 1'b0, tmp_x); cap_syn(S_RND19, tmp_x);
    syn_single(S_RND20, 1'b0, tmp_x); cap_syn(S_RND20, tmp_x);
    syn_single(S_RND21, 1'b0, tmp_x); cap_syn(S_RND21, tmp_x);
    syn_single(S_RND22, 1'b0, tmp_x); cap_syn(S_RND22, tmp_x);
    syn_single(S_RND23, 1'b0, tmp_x); cap_syn(S_RND23, tmp_x);

    // ---- Coverage closure (exact deterministic counts) ----------------------
    phase_tag = "coverage";
    check(cov_ana_frames == 48, "coverage: analysis CAP frames");
    check(cov_syn_frames == 46, "coverage: synthesis CAP frames");
    check(cov_ana_stream == 6,  "coverage: analysis streaming frames");
    check(cov_syn_stream == 6,  "coverage: synthesis streaming frames");
    check(cov_tie_pos == 1,     "coverage: positive GAP-1 tie");
    check(cov_tie_neg == 1,     "coverage: negative GAP-1 tie");
    check(cov_sat_ana == 2,     "coverage: analysis saturation rails");
    check(cov_sat_syn == 2,     "coverage: synthesis saturation rails");
    check(cov_impulse == 1,     "coverage: impulse group-delay cascade");
    check(cov_ana_abort == 2,   "coverage: analysis mid-frame aborts");
    check(cov_syn_abort == 2,   "coverage: synthesis mid-frame aborts");
    check(cov_idle_hold == 2,   "coverage: idle-hold sweeps");
    check(cov_ignore == 2,      "coverage: busy-ignore corrupted pulses");
    check(cov_resets == 23,     "coverage: reset epochs");
    check(cov_ana_busy == 48*LAT_A + 53, "coverage: analysis busy cycles");
    check(cov_syn_busy == 46*LAT_S + 17, "coverage: synthesis busy cycles");

    $display("COVERAGE: ana_frames=%0d syn_frames=%0d ana_stream=%0d syn_stream=%0d ties=%0d/%0d sat_ana=%0d sat_syn=%0d",
             cov_ana_frames, cov_syn_frames, cov_ana_stream, cov_syn_stream,
             cov_tie_pos, cov_tie_neg, cov_sat_ana, cov_sat_syn);
    $display("COVERAGE: impulse=%0d ana_abort=%0d syn_abort=%0d idle_hold=%0d ignore=%0d resets=%0d ana_busy=%0d syn_busy=%0d",
             cov_impulse, cov_ana_abort, cov_syn_abort, cov_idle_hold,
             cov_ignore, cov_resets, cov_ana_busy, cov_syn_busy);
    $display("PASS: tb_cmfb_edges all checks complete");
    $finish;
  end

endmodule
`default_nettype wire
