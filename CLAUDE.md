# X-drive robot

Agent instructions for this repo. Start with the README for the area you are
working in:

- [design/README.md](design/README.md): physical design, printed parts, vendor
  CAD, dated decisions.
- [pis/README.md](pis/README.md): the Raspberry Pis, their network, Ansible.
- [config/AGENTS.md](config/AGENTS.md): dotconfig environment files.
- [phone/README.md](phone/README.md): the Android phone app (League XDrive): status,
  voice, and the phone's audio API.

## REV Expansion Hub wiring

Before wiring anything to the REV Expansion Hub (REV-31-1153), or writing code
that uses one of its ports, read
[design/vendor/rev/PINOUT.md](design/vendor/rev/PINOUT.md). It has the pin
order of every port, voltage and current limits, and hook-up notes; REV's
diagram is [design/vendor/rev/hub_pinout.png](design/vendor/rev/hub_pinout.png).

- The hub is a 3.3 V logic device. Only the analog inputs accept 5 V.
- The pin order comes from REV's Control Hub diagram and has not been checked
  on this hub with a meter. Say so when giving wiring instructions, until
  PINOUT.md records that it has been checked.
- Do not answer hub pinout questions from memory. If PINOUT.md does not cover
  something, look it up at the sources it lists and add what you find to it.
