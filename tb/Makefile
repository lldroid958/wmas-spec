.PHONY: all band0_enc band0_dec_ms phy_timing clean

all: band0_enc band0_dec_ms phy_timing

band0_enc:
	$(MAKE) -f $(CURDIR)/band0_enc.mk

band0_dec_ms:
	$(MAKE) -f $(CURDIR)/band0_dec_ms.mk

phy_timing:
	$(MAKE) -f $(CURDIR)/phy_timing.mk

clean:
	rm -rf $(CURDIR)/sim_build_* $(CURDIR)/results.xml
