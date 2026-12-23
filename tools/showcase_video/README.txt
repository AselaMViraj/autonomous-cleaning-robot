Showcase video kit
==================
1. Copy this folder to the machine with the recording (laptop or Orin).
2. cd showcase_video && chmod +x render.sh
3. ./render.sh "/path/to/Screencast ....webm"
   (quick draft first:  H=720 CRF=26 ./render.sh "...webm")

Outputs: showcase_1080p.mp4 (portfolio / YouTube), showcase_github.mp4 (README, <10 MB),
         showcase_teaser.gif (top of README). Intermediate clips go to work/ (delete afterwards).

Change captions or end-card text: edit make_cards.py, then  python3 make_cards.py cards
(needs: pip install cairocffi, and the Inter font). Change timings/speeds: the SEGMENTS list in render.sh.
