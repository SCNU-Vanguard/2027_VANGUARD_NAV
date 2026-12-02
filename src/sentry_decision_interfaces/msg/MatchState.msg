# Publish complete current measurements periodically, including when values do not change.
# is_play uses the original serial convention: 4 = running. Adapt other referee enums.
std_msgs/Header header
uint8 is_play
# Meaning of mode=2 must be confirmed against the serial/vision protocol.
uint8 mode
uint16 own_hp
uint16 bullet_allowance
# HP of the outpost used to choose attack versus defense; select the side in the adapter.
uint16 outpost_hp
