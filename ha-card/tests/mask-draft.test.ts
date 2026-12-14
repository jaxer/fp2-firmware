import test from "node:test";
import assert from "node:assert/strict";
import { MaskDraft } from "../src/mask-draft.ts";

test("draft changes, undo/redo, branching and cancel never change observed geometry",()=>{
 const observed="00".repeat(40),a="ff".repeat(40),b="aa".repeat(40),draft=new MaskDraft();
 assert.equal(draft.change(observed,observed),false);
 assert.equal(draft.change(a,observed),true);
 assert.equal(draft.undo(observed),true);assert.equal(draft.value,observed);
 assert.equal(draft.redo(observed),true);assert.equal(draft.value,a);
 draft.undo(observed);draft.change(b,observed);assert.equal(draft.redo(observed),false);
 draft.cancel();assert.equal(draft.value,null);assert.deepEqual(draft.past,[]);assert.deepEqual(draft.future,[]);
 assert.equal(draft.undo(observed),false);assert.equal(observed,"00".repeat(40));
});
test("a complete pointer stroke consumes one undo checkpoint",()=>{
 const draft=new MaskDraft();draft.value="initial";draft.checkpoint(draft.value);
 draft.value="rectangle1";draft.value="rectangle2";
 assert.equal(draft.undo("observed"),true);assert.equal(draft.value,"initial");
 assert.equal(draft.redo("observed"),true);assert.equal(draft.value,"rectangle2");
});
