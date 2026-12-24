.PHONY: all band0_enc band0_dec_ms phy_timing phy_sync remap_limiter cmfb adpcm codec_pack plc subband_codec ctrl_sc ul_pc_ta hb96k lvds_exp hb96k_lvds_bridge ctrl_plane_top lex_ciem_endpoint phy_alloc_top clean

all: band0_enc band0_dec_ms phy_timing phy_sync remap_limiter cmfb adpcm codec_pack plc subband_codec ctrl_sc ul_pc_ta hb96k lvds_exp hb96k_lvds_bridge ctrl_plane_top lex_ciem_endpoint phy_alloc_top

band0_enc:
	$(MAKE) -f $(CURDIR)/band0_enc.mk

band0_dec_ms:
	$(MAKE) -f $(CURDIR)/band0_dec_ms.mk

phy_timing:
	$(MAKE) -f $(CURDIR)/phy_timing.mk

.PHONY: ul_ctrl_sync_top
all: ul_ctrl_sync_top
ul_ctrl_sync_top:
	$(MAKE) -f $(CURDIR)/ul_ctrl_sync_top.mk

phy_sync:
	$(MAKE) -f $(CURDIR)/phy_sync.mk

remap_limiter:
	$(MAKE) -f $(CURDIR)/remap_limiter.mk

cmfb:
	$(MAKE) -f $(CURDIR)/cmfb.mk

adpcm:
	$(MAKE) -f $(CURDIR)/adpcm.mk

codec_pack:
	$(MAKE) -f $(CURDIR)/codec_pack.mk

plc:
	$(MAKE) -f $(CURDIR)/plc.mk

subband_codec:
	$(MAKE) -f $(CURDIR)/subband_codec.mk

ctrl_sc:
	$(MAKE) -f $(CURDIR)/ctrl_sc.mk

ul_pc_ta:
	$(MAKE) -f $(CURDIR)/ul_pc_ta.mk

hb96k:
	$(MAKE) -f $(CURDIR)/hb96k.mk

lvds_exp:
	$(MAKE) -f $(CURDIR)/lvds_exp.mk

hb96k_lvds_bridge:
	$(MAKE) -f $(CURDIR)/hb96k_lvds_bridge.mk

ctrl_plane_top:
	$(MAKE) -f $(CURDIR)/ctrl_plane_top.mk

.PHONY: lex_mic_endpoint
all: lex_mic_endpoint
lex_mic_endpoint:
	$(MAKE) -f $(CURDIR)/lex_mic_endpoint.mk

lex_ciem_endpoint:
	$(MAKE) -f $(CURDIR)/lex_ciem_endpoint.mk

phy_alloc_top:
	$(MAKE) -f $(CURDIR)/phy_alloc_top.mk

.PHONY: reset_bridge
all: reset_bridge
reset_bridge:
	$(MAKE) -f $(CURDIR)/reset_bridge.mk

clean:
	rm -rf $(CURDIR)/sim_build_* $(CURDIR)/results.xml
