// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, it, beforeEach } from 'vitest';
import {
  PQCKeyManager,
  PQCSignatureService,
  SignedMessageBridge,
  canonicalAlgorithm,
  estimateSignatureSize,
  getPQCKeyManager,
  getPQCSignatureService,
  getRecommendedAlgorithm,
  getSignedMessageBridge,
  isAlgorithmSecure,
  resetPQCSingletons,
  type PQCAlgorithm,
} from '../../src/bridge/pqc-signatures.js';

describe('PQC integration security boundary', () => {
  beforeEach(() => resetPQCSingletons());

  it('does not generate cryptographic-looking key material without an explicit provider', () => {
    expect(() => new PQCKeyManager().generateKeyPair()).toThrow(/No reviewed cryptographic provider/);
  });

  it('does not sign messages without an explicit provider', async () => {
    const keyPair = {
      publicKey: new Uint8Array([1]),
      privateKey: new Uint8Array([2]),
      algorithm: 'ML-DSA-65' as const,
      keyId: 'unconfigured',
      createdAt: Date.now(),
    };
    await expect(new PQCSignatureService().sign('message', keyPair, 'did:mycelix:alice'))
      .rejects.toThrow(/No reviewed cryptographic provider/);
  });

  it('does not accept unverifiable signatures when the provider is unavailable', async () => {
    const signature = {
      signature: new Uint8Array([1, 2, 3]),
      algorithm: 'ML-DSA-65' as const,
      keyId: 'unknown',
      signerDid: 'did:mycelix:alice',
      signedAt: Date.now(),
      contentHash: '0'.repeat(64),
      nonce: 'nonce',
      protocolVersion: 2 as const,
    };
    const result = await new PQCSignatureService().verify('message', signature);
    expect(result.valid).toBe(false);
    expect(result.verificationStatus).toBe('unavailable');
  });

  it('does not allow the bridge to manufacture placeholder PQC keys', () => {
    expect(() => new SignedMessageBridge().generateHappKeyPair(
      'governance',
      'did:mycelix:governance-service'
    )).toThrow(/No reviewed cryptographic provider/);
  });

  it('rejects pre-standard algorithm-name aliases', () => {
    const legacy: PQCAlgorithm[] = [
      'Dilithium3',
      'Dilithium5',
      'Falcon512',
      'SPHINCS+',
      'Hybrid-Ed25519-Dilithium3',
    ];
    for (const algorithm of legacy) {
      expect(() => canonicalAlgorithm(algorithm)).toThrow(/cannot be relabeled/);
      expect(isAlgorithmSecure(algorithm)).toBe(false);
    }
  });

  it('does not conflate KEMs or classical signatures with post-quantum signatures', () => {
    expect(isAlgorithmSecure('ML-DSA-65')).toBe(true);
    expect(isAlgorithmSecure('ML-DSA-87')).toBe(true);
    expect(isAlgorithmSecure('SLH-DSA-SHA2-128s')).toBe(true);
    expect(isAlgorithmSecure('Ed25519')).toBe(false);
    expect(isAlgorithmSecure('ML-KEM-768')).toBe(false);
    expect(isAlgorithmSecure('Hybrid-Ed25519-ML-DSA-65')).toBe(false);
  });

  it('reports only signature sizes for supported signature algorithms', () => {
    expect(estimateSignatureSize('Ed25519')).toBe(64);
    expect(estimateSignatureSize('ML-DSA-65')).toBe(3309);
    expect(estimateSignatureSize('ML-DSA-87')).toBe(4627);
    expect(estimateSignatureSize('SLH-DSA-SHA2-128s')).toBe(7856);
    expect(() => estimateSignatureSize('ML-KEM-768')).toThrow(/No standardized signature size/);
    expect(() => estimateSignatureSize('Falcon512')).toThrow(/No standardized signature size/);
  });

  it('recommends FIPS signature profiles without claiming a provider is installed', () => {
    expect(getRecommendedAlgorithm('standard')).toBe('ML-DSA-65');
    expect(getRecommendedAlgorithm('high')).toBe('ML-DSA-87');
    expect(getRecommendedAlgorithm('maximum')).toBe('SLH-DSA-SHA2-128s');
  });

  it('keeps singleton factories stable but provider-unconfigured by default', () => {
    const manager = getPQCKeyManager();
    const service = getPQCSignatureService();
    const bridge = getSignedMessageBridge();
    expect(getPQCKeyManager()).toBe(manager);
    expect(getPQCSignatureService()).toBe(service);
    expect(getSignedMessageBridge()).toBe(bridge);
    expect(manager.primitiveProvider).toBeUndefined();
    resetPQCSingletons();
    expect(getPQCKeyManager()).not.toBe(manager);
  });
});
