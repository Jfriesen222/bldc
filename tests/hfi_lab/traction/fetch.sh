#!/bin/sh
# Optional, only for regenerating the reduced models. Keep the source data
# outside the checkout. generate.mjs checks the SHA-256 of every input.
set -eu
dest=${1:?Pass a directory outside the checkout for the source data}
mkdir -p "$dest"
cd "$dest"
download() {
	if [ ! -s "$1" ]; then
		curl -fLSs --retry 2 "$2" -o "$1.tmp"
		mv "$1.tmp" "$1"
	fi
}
syre=https://raw.githubusercontent.com/SyR-e/syre_public
for name in TeslaModel3 Tesla3D6 THOR PEIC_PM_V12 ICEM24; do
	ref=dcb2ceda3751e1356f56110cf29268bca655e492
	if [ "$name" = ICEM24 ]; then ref=67c17040a4f8073a21d02b2d3fd80bba1bf106e3; fi
	download "$name.mat" "$syre/$ref/motorExamples/$name.mat"
done
download prius.pdf https://www.osti.gov/servlets/purl/921783
download ornl.pdf https://info.ornl.gov/sites/publications/files/Pub31483.pdf
if [ ! -s measures_v2.csv ]; then
	download pmsm.zip https://www.kaggle.com/api/v1/datasets/download/wkirgsn/electric-motor-temperature
	unzip -p pmsm.zip measures_v2.csv > measures_v2.csv.tmp
	mv measures_v2.csv.tmp measures_v2.csv
fi
