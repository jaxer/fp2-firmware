// Local editing history only. Device writes belong to Fp2Client.
export class MaskDraft {
  value: string | null = null;
  past: string[] = [];
  future: string[] = [];

  cancel() {
    this.value = null;
    this.past = [];
    this.future = [];
  }
  checkpoint(mask: string) {
    this.past.push(mask);
    this.future = [];
  }
  change(mask: string, observed: string): boolean {
    if (mask === (this.value ?? observed)) return false;
    this.checkpoint(this.value ?? observed);
    this.value = mask;
    return true;
  }
  undo(observed: string): boolean {
    if (!this.past.length) return false;
    this.future.push(this.value ?? observed);
    this.value = this.past.pop()!;
    return true;
  }
  redo(observed: string): boolean {
    if (!this.future.length) return false;
    this.past.push(this.value ?? observed);
    this.value = this.future.pop()!;
    return true;
  }
}
