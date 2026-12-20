CXX := clang++
CXXFLAGS := -std=c++17 -O3 -Wall -Wextra -Wno-unused-parameter -pthread
FT_CFLAGS := $(shell freetype-config --cflags)
FT_LIBS := $(shell freetype-config --libs)
PNG_CFLAGS := $(shell libpng16-config --cflags)
PNG_LIBS := $(shell libpng16-config --ldflags)

REPO_ROOT := $(abspath ../..)
FONT_PATH := $(REPO_ROOT)/crates/greenlight-compositor/assets/Inter-Regular.ttf
ATLAS_RGB := $(REPO_ROOT)/crates/greenlight-kodo/assets/kodo-msdf-atlas.rgb
ATLAS_RS := $(REPO_ROOT)/crates/greenlight-kodo/src/msdf/atlas_data.rs
ASSETS_DIR := $(REPO_ROOT)/crates/greenlight-kodo/assets
OEM_ASSETS_DIR := $(REPO_ROOT)/assets/carplay-oem
PREVIEW_DIR := $(HOME)/.local/share/mini-preview/greenlight/kodo-rust-preview

.PHONY: all bake icons crest-normal clean

all: msdf_baker mazda_icon mazda_crest_normal

msdf_baker: msdf_baker.cpp
	$(CXX) $(CXXFLAGS) $(FT_CFLAGS) $(PNG_CFLAGS) -o $@ $< $(FT_LIBS) $(PNG_LIBS)

mazda_icon: mazda_icon.cpp mazda_emblem_sdf.hpp
	$(CXX) $(CXXFLAGS) $(PNG_CFLAGS) -o $@ $< $(PNG_LIBS)

mazda_crest_normal: mazda_crest_normal.cpp mazda_emblem_sdf.hpp
	$(CXX) $(CXXFLAGS) $(PNG_CFLAGS) -o $@ $< $(PNG_LIBS)

bake: msdf_baker
	mkdir -p $(ASSETS_DIR) $(PREVIEW_DIR)
	./msdf_baker \
		--font "$(FONT_PATH)" \
		--out-rgb "$(ATLAS_RGB)" \
		--out-rs "$(ATLAS_RS)" \
		--out-specimen "$(PREVIEW_DIR)/msdf-specimen.png" \
		--out-atlas-png "$(PREVIEW_DIR)/msdf-atlas-debug.png"

icons: mazda_icon
	mkdir -p $(ASSETS_DIR) $(OEM_ASSETS_DIR) $(PREVIEW_DIR)
	./mazda_icon --out-dir "$(ASSETS_DIR)" --mirror-dir "$(OEM_ASSETS_DIR)" --preview-256 "$(PREVIEW_DIR)/carplay-mazda-oem-256.png"

crest-normal: mazda_crest_normal
	mkdir -p $(ASSETS_DIR) $(PREVIEW_DIR)
	./mazda_crest_normal \
		--out-rle "$(ASSETS_DIR)/mazda-crest-normal.rle" \
		--out-png "$(PREVIEW_DIR)/mazda-crest-normal.png"

clean:
	rm -f msdf_baker mazda_icon mazda_crest_normal
