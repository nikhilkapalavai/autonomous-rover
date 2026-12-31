# Road damage from street photos

Finds cracks and potholes in photos taken from a car, works out where each one is, and ranks
50 m stretches of road by how much they need repair.

**Status:** every step runs from start to finish, but only a small trial detector has been trained,
so there are no real results yet. The trial used 800 photos at 320 pixels for 5 passes on a laptop.
It scored F1 0.37 (95% range 0.34 to 0.40) on the 467 photos kept for choosing the cut-off. That is
slightly flattering, because the cut-off was chosen on the same photos. It found none of their 19
potholes. The 961 test photos have not been scored and are being saved for the full training.

## How it works

1. **Find damage** in each photo with a small YOLO detector: cracks along the road, cracks across
   it, crocodile cracking and potholes.
2. **Place it on the map** from the photo's GPS, the direction of travel and where the box sits in
   the picture. Nobody records which way the phone was pointing, so `roadcheck.aim` measures it: as
   the car drives, everything in view spreads out from the spot on the horizon it is heading for.
3. **Join repeats.** The same pothole shows up in several photos and trips. Each photo's finds are
   matched to known defects by the method the rover uses to track moving obstacles.
4. **Rank the road.** Damage counts for more if it is a serious kind, large, or seen again in
   other photos. The page also shows how often a stretch stays in the worst 10 when the weights
   are changed at random.

## Choices that keep the results honest

- **No street is in both training and test.** The United States photos are frames from Street View
  drives with their numbers shuffled, and the dataset does not mention it. My first split kept
  neighbouring numbers together, which did nothing: 368 of its 900 test photos had a
  look-alike outside the test set. `roadcheck.alike` now matches the photos themselves, keeps matching
  photos on one side, and drops training photos with even a weak match to a held-out one.
- **The confidence cut-off is chosen on separate photos**, then the test photos are scored once.
- **The error range redraws whole groups of matching photos**, because photos of the same street
  are not independent.

## Limits

- Positions are a few metres off. GPS is imprecise, and the camera is assumed to sit 1.3 m up and
  see a flat road. Its tilt is measured, but being 2 degrees out moves a spot 10 m away by up to
  4 m.
- The detector learns partly from Street View photos and is then used on phone photos, so it
  may do worse there. The tool to check that is ready (step 3 below), but nobody has marked the
  photos yet.
- Every labelled United States photo has damage in it, so the test says nothing about false alarms
  on clean roads. It also has only about 30 potholes, too few for a firm pothole score.
- The ranking weights are my judgement. This is not the official Pavement Condition Index.
- KartaView photos are about 17 m apart, so a crack shows clearly in only one photo per trip, and
  just 119 of the 449 photos have another trip passing the same way. Joining repeats changed nothing
  in the trial map.
- The street photos are from 2024 and 2025, so the map does not show today's road.

## Photos

| Source | Used for | Terms |
| --- | --- | --- |
| [RDD2022](https://figshare.com/articles/dataset/21431547) (Arya et al.) | Training and testing | The record states no licence, and the United States photos are from Google Street View. Not copied into this repository. |
| [KartaView](https://kartaview.org) | The map, because its photos have GPS | CC BY-SA 4.0. Faces and number plates are already blurred. |

## Run it

**1. Train**, which needs a graphics card. Without one, [Kaggle](https://www.kaggle.com) lends them out
for free: `python -m roadcheck.kaggle` writes `data/train_on_kaggle.ipynb`, a notebook with this code
inside it. Import it there and follow the steps at the top. On a computer with a card, first install PyTorch for that card from
[pytorch.org](https://pytorch.org/get-started/locally), because on Windows the usual install cannot
use one. Then, from this folder:

    pip install -r requirements.txt
    python -m roadcheck.full

This downloads the labelled photos (2.3 GB) and the starting detector, trains, scores the test
photos once and packs the detector and its scores into `data/roads.zip`. If it stops partway, run it
again and it carries on.

**2. Make the map**, on any computer. Unzip `roads.zip` into `data/runs` and use the cut-off the
training printed for `--confidence`. The map is written to `data/trips/map.html`.

    python -m roadcheck.survey data/runs/roads/weights/best.pt 11617281 10423561 10421577 --confidence 0.3

**3. Check it on the map's own photos.** The first command writes `data/trips/label.html`, a page for
marking damage by hand on 100 photos picked at random. The second scores the detector against
those marks, clean photos included.

    python -m roadcheck.street page 11617281 10423561 10421577
    python -m roadcheck.street score data/runs/roads/weights/best.pt street_labels.json --confidence 0.3

Tests need only numpy, scipy and pytest: `PYTHONPATH=. python -m pytest test`
