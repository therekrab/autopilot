Installation
============

Get up and running with Autopilot in minutes.

Install via vendordep
---------------------

In VS code, press ``Ctrl-Shift-P`` or click the WPILib icon in the top right to
open the command palette. Search and select ``Manage Vendor Libraries``.

.. image:: install1.png
   :width: 600

Then select ``Install New Libraries (online)``:

.. image:: install2.png
   :width: 600

For WPILib 2027.1-1.0-beta, enter the vendordep URL:
``https://raw.githubusercontent.com/AZ-First/autopilot/refs/heads/wpilib-2027-beta1/vendordep.json``.

Run a build to finish up, and you've got Autopilot installed. The published
vendordep includes the Autopilot Maven artifact, so robot projects do not need
to add JitPack separately.
It's available with the package name ``com.therekrab.autopilot``.

You *may* have to reopen your editor if suggestions aren't loading right away.

To read about how Autopilot works, check out :doc:`usage`.
