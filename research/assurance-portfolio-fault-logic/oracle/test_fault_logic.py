import random
import unittest

from fault_logic import (
    Bindings, Coverage, Currentness, Disposition, FaultKey, Gate, Model, ModelError,
    Node, brute_force, evaluate,
)

DS = "sha256:" + "a" * 64
PD = "sha256:" + "b" * 64
AD = "sha256:" + "c" * 64
B = Bindings(DS, PD, AD, 100_000)

def key(i, dim=1):
    return FaultKey(dim, "sha256:" + f"{i:064x}")

def atom(name, i, dim=1, current=Currentness.CURRENT, coverage=True):
    return Node(name, Gate.ATOM, key=key(i, dim), currentness=current,
                coverage=Coverage.COMPLETE if coverage else Coverage.INCOMPLETE("unknown branch"))

def gate(name, kind, children, required=0):
    return Node(name, kind, tuple(children), required=required)

def model(nodes, roots=("root",)):
    return Model("fixture", DS, PD, AD, tuple(nodes), tuple(roots))

class FaultLogicTests(unittest.TestCase):
    def test_atom(self):
        m=model([atom("root",1)])
        self.assertEqual(evaluate(m,B).minimal_cut_sets,(frozenset({key(1)}),))

    def test_all_of(self):
        m=model([atom("a",1),atom("b",2),gate("root",Gate.ALL_OF,["a","b"])])
        self.assertEqual(set(evaluate(m,B).minimal_cut_sets),{frozenset({key(1)}),frozenset({key(2)})})

    def test_any_of(self):
        m=model([atom("a",1),atom("b",2),gate("root",Gate.ANY_OF,["a","b"])])
        self.assertEqual(evaluate(m,B).minimal_cut_sets,(frozenset({key(1),key(2)}),))

    def test_two_of_three(self):
        m=model([atom("a",1),atom("b",2),atom("c",3),gate("root",Gate.AT_LEAST,["a","b","c"],2)])
        self.assertEqual(set(evaluate(m,B).minimal_cut_sets),{
            frozenset({key(1),key(2)}),frozenset({key(1),key(3)}),frozenset({key(2),key(3)})})

    def test_one_of_three(self):
        m=model([atom("a",1),atom("b",2),atom("c",3),gate("root",Gate.AT_LEAST,["a","b","c"],1)])
        self.assertEqual(evaluate(m,B).minimal_cut_sets,(frozenset({key(1),key(2),key(3)}),))

    def test_nested_fallback(self):
        m=model([atom("a",1),atom("b",2),atom("db",3),
                 gate("fallback",Gate.ANY_OF,["a","b"]),
                 gate("root",Gate.ALL_OF,["fallback","db"])])
        self.assertEqual(set(evaluate(m,B).minimal_cut_sets),{
            frozenset({key(1),key(2)}),frozenset({key(3)})})

    def test_common_cause_alias(self):
        m=model([atom("x1",9),atom("x2",9),gate("root",Gate.ANY_OF,["x1","x2"])])
        self.assertEqual(evaluate(m,B).minimal_cut_sets,(frozenset({key(9)}),))

    def test_dimension_qualifies_identity(self):
        m=model([atom("a",1,1),atom("b",1,2),gate("root",Gate.ANY_OF,["a","b"])])
        self.assertEqual(evaluate(m,B).minimal_cut_sets,(frozenset({key(1,1),key(1,2)}),))

    def test_duplicate_child_cannot_inflate_quorum(self):
        m=model([atom("a",1),atom("b",2),gate("root",Gate.AT_LEAST,["a","a","b"],2)])
        with self.assertRaisesRegex(ModelError,"DUPLICATE_CHILD"):
            evaluate(m,B)

    def test_unknown_or_incomplete_has_no_number(self):
        m=model([atom("root",1,current=Currentness.UNKNOWN)])
        r=evaluate(m,B)
        self.assertEqual(r.disposition,Disposition.INCOMPLETE)
        self.assertIsNone(r.minimum_cut_cardinality)
        self.assertEqual(r.minimal_cut_sets,())

    def test_stale_and_revoked_rejected(self):
        for state in (Currentness.STALE,Currentness.REVOKED):
            with self.subTest(state=state), self.assertRaises(ModelError):
                evaluate(model([atom("root",1,current=state)]),B)

    def test_budget_exhaustion_has_no_partial_answer(self):
        m=model([atom(f"a{i}",i+1) for i in range(8)]+[gate("root",Gate.ANY_OF,[f"a{i}" for i in range(8)])])
        b=Bindings(DS,PD,AD,5)
        r=evaluate(m,b)
        self.assertEqual(r.disposition,Disposition.BUDGET_EXCEEDED)
        self.assertEqual(r.minimal_cut_sets,())
        self.assertIsNone(r.minimum_cut_cardinality)

    def test_lazy_large_threshold(self):
        m=model([atom(f"a{i}",i+1) for i in range(128)]+[
            gate("root",Gate.AT_LEAST,[f"a{i}" for i in range(128)],64)])
        r=evaluate(m,Bindings(DS,PD,AD,32))
        self.assertEqual(r.disposition,Disposition.BUDGET_EXCEEDED)
        self.assertEqual(r.minimal_cut_sets,())

    def test_generated_models_match_separate_truth_table(self):
        rng=random.Random(20261218)
        for case in range(240):
            n=rng.randint(2,5)
            nodes=[atom(f"a{i}",i+1) for i in range(n)]
            available=[f"a{i}" for i in range(n)]
            idx=0
            while len(available)>1:
                width=rng.randint(2,min(3,len(available)))
                picked=rng.sample(available,width)
                kind=rng.choice([Gate.ALL_OF,Gate.ANY_OF,Gate.AT_LEAST])
                required=rng.randint(1,width) if kind is Gate.AT_LEAST else 0
                node_id=f"g{idx}"; idx+=1
                nodes.append(gate(node_id,kind,picked,required))
                available=[x for x in available if x not in picked]+[node_id]
            m=model(nodes,(available[0],))
            self.assertEqual(evaluate(m,B).minimal_cut_sets,brute_force(m),f"generated case {case}")

if __name__ == "__main__":
    unittest.main(verbosity=2)
