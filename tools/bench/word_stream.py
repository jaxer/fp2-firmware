"""Assemble checksummed, self-indexed diagnostic words; never fill lost data."""


def word_hash(words):
    value = 2166136261
    for word in words:
        value = ((value ^ word) * 16777619) & 0xFFFFFFFF
    return value


class WordStreams:
    def __init__(self, detail_words, path_words, versions=None):
        self.sizes = (detail_words, detail_words, path_words)
        self.pending = {}
        self.errors = 0
        self.versions = versions or {}

    def feed(self, kind, value, half, stamp):
        tag = value >> 16
        epoch = tag >> 11
        index = tag & 2047
        size = self.sizes[kind] + 1
        if index >= size:
            return
        key = (kind, epoch)
        pending = self.pending.get(key)
        if pending is None or stamp - pending["t"] > 600:
            pending = dict(t=stamp, halves=[None] * (size * 2), count=0, done=False)
            self.pending[key] = pending
        offset = 2 * index + half
        data = value & 65535
        if offset >= 2 * pending.get("size", size):
            return
        if pending["halves"][offset] not in (None, data):
            # Restart/epoch reuse or inconsistent source: discard the entire
            # partial capture, rather than retaining unprovable old words.
            self.errors += 1
            self.pending.pop(key)
            return self.feed(kind, value, half, stamp)
        pending["t"] = stamp
        if pending["done"]:
            return
        if pending["halves"][offset] is None:
            pending["count"] += 1
        pending["halves"][offset] = data
        if "size" not in pending and None not in pending["halves"][:2]:
            magic = pending["halves"][0] | (pending["halves"][1] << 16)
            pending["size"] = self.versions.get(kind, {}).get(magic, size - 1) + 1
            pending["count"] = sum(
                x is not None for x in pending["halves"][: 2 * pending["size"]]
            )
        size = pending.get("size", size)
        if pending["count"] != size * 2:
            return
        parts = pending["halves"][: 2 * size]
        words = [lo | (hi << 16) for lo, hi in zip(parts[::2], parts[1::2])]
        if word_hash(words[:-1]) != words[-1]:
            self.errors += 1
            self.pending.pop(key)
            return
        pending["done"] = True
        return words[:-1]
