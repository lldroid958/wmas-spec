.PHONY: all band0_enc band0_dec_ms phy_timing phy_sync remap_limiter cmfb adpcm codec_pack plc subband_codec clean

all: band0_enc band0_dec_ms phy_timing phy_sync remap_limiter cmfb adpcm codec_pack plc subband_codec

band0_enc:
	$(MAKE) -f $(CURDIR)/band0_enc.mk

band0_dec_ms:
	$(MAKE) -f $(CURDIR)/band0_dec_ms.mk

phy_timing:
	$(MAKE) -f $(CURDIR)/phy_timing.mk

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

clean:
	rm -rf $(CURDIR)/sim_build_* $(CURDIR)/results.xml
