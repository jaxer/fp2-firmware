import type { HomeAssistant } from "./types.ts";

type Connection = HomeAssistant["connection"];
type Callback = Parameters<Connection["subscribeEvents"]>[0];

/** Owns one HA event subscription, including a late subscription acknowledgement. */
export class EventSubscription {
  private unsubscribe?: () => void;
  private pending = false;
  private disposed = false;

  private type: string;
  private callback: Callback;

  constructor(type: string, callback: Callback) {
    this.type = type;
    this.callback = callback;
  }

  attach(connection: Connection): void {
    if (this.disposed || this.unsubscribe || this.pending) return;
    this.pending = true;
    void connection
      .subscribeEvents((event) => {
        if (!this.disposed) this.callback(event);
      }, this.type)
      .then((unsubscribe) => {
        this.pending = false;
        if (this.disposed) unsubscribe();
        else this.unsubscribe = unsubscribe;
      })
      .catch(() => {
        // A later attach may retry; never retry a service mutation here.
        this.pending = false;
      });
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.unsubscribe?.();
    this.unsubscribe = undefined;
  }
}
