# golf-cart

A live rig calibrated while its own stack runs: a VLP-32C, a Seyond Falcon and three
cameras (left, right, ZED), with a solid 600 mm board.

```bash
lctk init --example golf-cart my-cart && cd my-cart
# start the cart's sensor stack, then:
lctk plan --live --stamps      # every sensor resolves; stamps are sane
lctk run                       # walk the board; Ctrl+C to finish
```

While it runs, the solved tree is published on `/lctk/tf_static`, not `/tf_static`, so it
does not compete with the cart's own sensor-kit TF.

To write the result back into the cart's Autoware sensor kit, uncomment `anchor:` and
`export:` in `lctk.yaml` and fix the paths and kit entry names. `lctk plan` then shows
what each entry would change, in degrees, millimetres and sigmas, before `lctk run`
writes anything. A "not usable" result is never exported.

The topics are stated in `lctk.yaml` because the sensor names do not appear in them;
`lctk init --from-live` drafts them from the running graph instead.
