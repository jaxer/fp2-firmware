import test from "node:test";
import assert from "node:assert/strict";
import { EventSubscription } from "../src/subscriptions.ts";
import type { HomeAssistant } from "../src/types.ts";

function connection() {
  const requests: {
    callback: (event: unknown) => void;
    type: string;
    resolve: (unsubscribe: () => void) => void;
    reject: (error: Error) => void;
  }[] = [];
  const value: HomeAssistant["connection"] = {
    subscribeEvents: (callback, type) => new Promise((resolve, reject) => {
      requests.push({ callback, type, resolve, reject });
    }),
  };
  return { value, requests };
}
const settle = async () => { await Promise.resolve(); await Promise.resolve(); };

test("pending and acknowledged attaches own exactly one subscription", async () => {
  const c = connection(), received: unknown[] = [];
  const sub = new EventSubscription("targets", (event) => received.push(event));
  sub.attach(c.value);
  sub.attach(c.value);
  assert.equal(c.requests.length, 1);
  assert.equal(c.requests[0].type, "targets");
  c.requests[0].callback({ data: 1 });
  assert.deepEqual(received, [{ data: 1 }]);
  let disposed = 0;
  c.requests[0].resolve(() => disposed++);
  await settle();
  sub.attach(c.value);
  assert.equal(c.requests.length, 1);
  sub.dispose();
  sub.dispose();
  c.requests[0].callback({ data: 2 });
  sub.attach(c.value);
  assert.equal(disposed, 1);
  assert.equal(received.length, 1);
  assert.equal(c.requests.length, 1);
});

test("dispose before acknowledgement releases the late subscription", async () => {
  const c = connection();
  let events = 0, disposed = 0;
  const sub = new EventSubscription("cache", () => events++);
  sub.attach(c.value);
  sub.dispose();
  c.requests[0].callback({});
  c.requests[0].resolve(() => disposed++);
  await settle();
  assert.equal(events, 0);
  assert.equal(disposed, 1);
});

test("failure can retry on attach without creating an automatic retry", async () => {
  const c = connection();
  const sub = new EventSubscription("targets", () => {});
  sub.attach(c.value);
  c.requests[0].reject(new Error("disconnected"));
  await settle();
  assert.equal(c.requests.length, 1);
  sub.attach(c.value);
  assert.equal(c.requests.length, 2);
  sub.dispose();
  c.requests[1].reject(new Error("closed"));
  await settle();
  sub.attach(c.value);
  assert.equal(c.requests.length, 2);
});
