.PHONY: all band0_enc band0_dec_ms phy_timing cmfb clean

all: band0_enc band0_dec_ms phy_timing cmfb

band0_enc:
	$(MAKE) -f $(CURDIR)/band0_enc.mk

band0_dec_ms:
	$(MAKE) -f $(CURDIR)/band0_dec_ms.mk

phy_timing:
	$(MAKE) -f $(CURDIR)/phy_timing.mk

cmfb:
	$(MAKE) -f $(CURDIR)/cmfb.mk

clean:
	rm -rf $(CURDIR)/sim_build_* $(CURDIR)/results.xml
