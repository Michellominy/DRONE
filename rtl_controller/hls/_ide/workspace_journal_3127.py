# 2026-10-31T11:39:43.214794197
import vitis

client = vitis.create_client()
client.set_workspace(path="hls")

vitis.dispose()

