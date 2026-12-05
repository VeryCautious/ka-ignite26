"""Minecraft-Bruecke: die Live-Karte des Fleet-Servers als Bloecke in einer Minecraft-Welt.

    Lidar -> fleet_client.py -> fleet_server.py --HTTP--> mc_bridge.py --RCON--> Minecraft-Server (Java Edition)

Module (nur Standardbibliothek + numpy; preview.py braucht zusaetzlich Pillow):
    rcon.py        RCON-Client (Source-RCON, wie ihn der Minecraft-Server spricht) + Verbindungs-Pool
    blocks.py      Blockmodell: Soll-/Ist-Volumen, Differenz -> wenige grosse fill-Befehle
    builder.py     Kartenprodukte (2D-Raster, Waende, Tueren, 3D-Punkte, Spuren) -> Soll-Volumen
    bridge.py      Hauptschleife: Fleet-Server abfragen, Bloecke/Figuren/Anzeige in Minecraft nachfuehren
    fakeserver.py  nachgebauter Minecraft-RCON-Server fuer Tests und Vorschau (ohne Minecraft)
    preview.py     Schraegbild der gebauten Bloecke als PNG

Bedienung und Einrichtung: MINECRAFT.md, Aufruf: mc_bridge.py.
"""
